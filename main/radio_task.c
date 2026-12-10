#include "radio_task.h"
#include "app_events.h"
#include "receiver.h"
#include "crsf.h"
#include "rc_input.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 4096 bytes: parser, buffers and driver calls with ample margin */
#define RADIO_TASK_STACK_SIZE       4096
/* Highest app priority: the UART buffer must be drained before it overflows */
#define RADIO_TASK_PRIORITY         5

/* 64: the largest CRSF frame, so one read can hold a whole frame */
#define RADIO_BUFFER_SIZE           64
/* 100 ms: bounds how late a link loss is noticed when no bytes arrive at all */
#define RADIO_READ_TIMEOUT_MS       100
/* 500 ms: rides out short packet bursts lost at low ELRS rates, still stops the arm quickly */
#define RADIO_LINK_TIMEOUT_MS       500

/** @brief Context for the radio task */
typedef struct {
    QueueHandle_t       input_queue;
    EventGroupHandle_t  events;
} radio_task_ctx_t;

static const char *TAG = "radio";

static bool started = false;
static radio_task_ctx_t ctx;

/**
 * @brief Process received bytes and update the input queue if a complete frame is decoded
 * @param parser The CRSF parser
 * @param data The received bytes
 * @param length The number of received bytes
 * @return true if a complete frame was decoded and the input queue was updated, false otherwise
 */
static bool process_bytes(crsf_parser_t *parser, const uint8_t *data, size_t length)
{
    crsf_channels_t channels = {0};
    bool frame_received = false;

    for (size_t i = 0; i < length; i++) {
        bool ready;
        (void)crsf_parser_feed(parser, data[i], &channels, &ready);
        frame_received |= ready;
    }

    if (frame_received == false) {
        return false;
    }

    rc_input_t input;

    if (rc_input_decode(&channels, &input) != RC_INPUT_OK) {
        return false;
    }

    (void)xQueueOverwrite(ctx.input_queue, &input);
    return true;
}

/** 
 * @brief Sets the link state and logs the transition which means that the link status has changed
 * @param link_ok The new link state
 */
static void set_link_state(bool link_ok)
{
    bool was_ok = ((xEventGroupGetBits(ctx.events) & APP_EVENT_LINK_OK) != 0);

    if (link_ok == was_ok) {
        return;
    }

    if (link_ok == true) {
        (void)xEventGroupSetBits(ctx.events, APP_EVENT_LINK_OK);
        ESP_LOGI(TAG, "Link up");
        return;
    }

    (void)xEventGroupClearBits(ctx.events, APP_EVENT_LINK_OK);
    ESP_LOGW(TAG, "Link lost");
}

/** 
 * @brief Main task function for handling radio communication
 * @param arg The task argument
 */
static void radio_task(void *arg)
{
    (void)arg;

    crsf_parser_t parser;
    (void)crsf_parser_init(&parser);

    uint8_t buffer[RADIO_BUFFER_SIZE];
    TickType_t last_frame = xTaskGetTickCount();

    while (1) {
        size_t received = 0;
        (void)receiver_read(buffer, sizeof(buffer), &received, RADIO_READ_TIMEOUT_MS);

        TickType_t now = xTaskGetTickCount();

        // If a complete frame was received, update the last_frame timestamp and set the link state to OK
        if (process_bytes(&parser, buffer, received) == true) {
            last_frame = now;
            set_link_state(true);
            continue;
        }

        // If no complete frame was received, check if the link has timed out
        if ((now - last_frame) >= pdMS_TO_TICKS(RADIO_LINK_TIMEOUT_MS)) {
            set_link_state(false);
        }
    }
}

esp_err_t radio_task_start(QueueHandle_t input_queue, EventGroupHandle_t events)
{
    if (started == true) {
        return ESP_ERR_INVALID_STATE;
    }

    if ((input_queue == NULL) || (events == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    ctx.input_queue = input_queue;
    ctx.events      = events;

    if (xTaskCreate(radio_task, "radio", RADIO_TASK_STACK_SIZE, NULL, RADIO_TASK_PRIORITY, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    started = true;
    return ESP_OK;
}
