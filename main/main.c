#include "bsp.h"
#include "servo.h"
#include "rc_input.h"
#include "radio_task.h"
#include "app_events.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include <stdio.h>
#include <stdbool.h>

/* 1500 us: nominal center of a hobby servo */
#define SERVO_START_PULSE_US        1500
/* Staggered start: each MG995 draws a current peak (~1-2 A) when it starts moving */
#define SERVO_START_STAGGER_MS      100

/* Length 1: xQueueOverwrite keeps only the newest input, never a backlog of old ones */
#define INPUT_QUEUE_LENGTH          1
#define INPUT_REPORT_PERIOD_MS      1000

static const char switch_pos_letters[] = {
    [RC_SWITCH_POS_LOW]  = 'L',
    [RC_SWITCH_POS_MID]  = 'M',
    [RC_SWITCH_POS_HIGH] = 'H',
};

static void print_input_report(QueueHandle_t input_queue, EventGroupHandle_t events)
{
    if ((xEventGroupGetBits(events) & APP_EVENT_LINK_OK) == 0) {
        printf("Link: LOST\n");
        return;
    }

    rc_input_t input;
    if (xQueuePeek(input_queue, &input, 0) != pdTRUE) {
        printf("Link: OK, no input yet\n");
        return;
    }

    printf("Link: OK | L(%+.2f, %+.2f) R(%+.2f, %+.2f) | SA %c SB %c SC %c SD %c\n",
           input.axes[RC_AXIS_LEFT_X],  input.axes[RC_AXIS_LEFT_Y],
           input.axes[RC_AXIS_RIGHT_X], input.axes[RC_AXIS_RIGHT_Y],
           switch_pos_letters[input.switches[RC_SWITCH_SA]],
           switch_pos_letters[input.switches[RC_SWITCH_SB]],
           switch_pos_letters[input.switches[RC_SWITCH_SC]],
           switch_pos_letters[input.switches[RC_SWITCH_SD]]);
}

void app_main(void)
{
    ESP_ERROR_CHECK(bsp_init());

    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        ESP_ERROR_CHECK(servo_set_pulse_us(servo_i, SERVO_START_PULSE_US));
        vTaskDelay(pdMS_TO_TICKS(SERVO_START_STAGGER_MS));
    }

    QueueHandle_t input_queue = xQueueCreate(INPUT_QUEUE_LENGTH, sizeof(rc_input_t));
    EventGroupHandle_t events = xEventGroupCreate();
    if ((input_queue == NULL) || (events == NULL)) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    ESP_ERROR_CHECK(radio_task_start(input_queue, events));

    while (1) {
        print_input_report(input_queue, events);
        vTaskDelay(pdMS_TO_TICKS(INPUT_REPORT_PERIOD_MS));
    }
}
