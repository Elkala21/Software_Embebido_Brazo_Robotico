#include "radio_task.h"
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
    QueueHandle_t       input_queue;    // Queue for RC input data
    EventGroupHandle_t  events;         // Event group for signaling link status
} radio_task_ctx_t;

static const char *TAG = "radio";

static bool started = false; // Flag indicating whether the radio task has been started
static radio_task_ctx_t ctx; // The context for the radio task, including input queue and event group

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

    // Feed each byte to the CRSF parser and check if a complete frame is ready
    for (size_t i = 0; i < length; i++) {
        bool ready;
        (void)crsf_parser_feed(parser, data[i], &channels, &ready);
        frame_received |= ready;
    }

    // If a complete frame was received, decode the channels into RC input and update the input queue
    if (frame_received == false) {
        return false;
    }

    rc_input_t input;
    // Decode the channels into RC input; if decoding fails, return false
    if (rc_input_decode(&channels, &input) != RC_INPUT_OK) {
        return false;
    }

    // Update the input queue with the new RC input; overwrite any existing data to keep only the latest input
    (void)xQueueOverwrite(ctx.input_queue, &input);
    return true;
}

/** 
 * @brief Sets the link state and logs the transition which means that the link status has changed
 * @param link_ok The new link state
 */
static void set_link_state(bool link_ok)
{
    // Check the current link state from the event group
    bool was_ok = ((xEventGroupGetBits(ctx.events) & RADIO_TASK_EVENT_LINK_OK) != 0);

    // If the link state has not changed, do nothing
    if (link_ok == was_ok) {
        return;
    }

    // If the link state has changed, update the event group and log the new state
    if (link_ok == true) {
        (void)xEventGroupSetBits(ctx.events, RADIO_TASK_EVENT_LINK_OK);
        ESP_LOGI(TAG, "Link up");
        return;
    }

    // If the link state has changed to down, clear the event group bit and log the link loss
    (void)xEventGroupClearBits(ctx.events, RADIO_TASK_EVENT_LINK_OK);
    ESP_LOGW(TAG, "Link lost");
}

/** 
 * @brief Main task function for handling radio communication
 * @param arg The task argument
 */
static void radio_task(void *arg)
{
    (void)arg;

    // Initialize the CRSF parser for decoding incoming radio frames
    crsf_parser_t parser;
    (void)crsf_parser_init(&parser);

    uint8_t buffer[RADIO_BUFFER_SIZE];              // Buffer for receiving radio data
    TickType_t last_frame = xTaskGetTickCount();    // Timestamp of the last successfully received frame

    // Main loop for receiving and processing radio data
    while (1) {
        size_t received = 0;                                                            // Number of bytes received from the radio
        (void)receiver_read(buffer, sizeof(buffer), &received, RADIO_READ_TIMEOUT_MS);  // Read bytes from the radio receiver into the buffer with a timeout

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
    // Check if the radio task has already been started; if so, return an error indicating invalid state
    if (started == true) {
        return ESP_ERR_INVALID_STATE;
    }

    // Check if the provided input queue and event group are NULL; if so, return an error indicating invalid argument
    if ((input_queue == NULL) || (events == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    // Set the input queue in the context for the radio task
    ctx.input_queue = input_queue;  
    ctx.events      = events;       
    
    // Create the radio task with the specified stack size and priority; if it fails, return an error indicating no memory
    if (xTaskCreate(radio_task, "radio", RADIO_TASK_STACK_SIZE, NULL, RADIO_TASK_PRIORITY, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    // Set the started flag to true to indicate that the radio task has been successfully started
    started = true;
    return ESP_OK;
}
