#include "bsp.h"
#include "rc_input.h"
#include "radio_task.h"
#include "control_task.h"
#include "monitor_task.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include <stddef.h>

/* Length 1: xQueueOverwrite keeps only the newest input, never a backlog of old ones */
#define INPUT_QUEUE_LENGTH          1

void app_main(void)
{
    ESP_ERROR_CHECK(bsp_init());

    QueueHandle_t input_queue = xQueueCreate(INPUT_QUEUE_LENGTH, sizeof(rc_input_t));
    EventGroupHandle_t events = xEventGroupCreate();
    if ((input_queue == NULL) || (events == NULL)) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    ESP_ERROR_CHECK(radio_task_start(input_queue, events));
    ESP_ERROR_CHECK(control_task_start(input_queue, events));
    ESP_ERROR_CHECK(monitor_task_start());
}
