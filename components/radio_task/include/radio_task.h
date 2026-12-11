#ifndef RADIO_TASK_H
#define RADIO_TASK_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

/* Set in the event group while CRSF frames keep arriving */
#define RADIO_TASK_EVENT_LINK_OK   ((EventBits_t)1U << 0)

/** 
 * @brief Starts the task that decodes the receiver and publishes the newest
 * rc_input_t with xQueueOverwrite: input_queue must have length 1 and item
 * size sizeof(rc_input_t). Keeps RADIO_TASK_EVENT_LINK_OK in events up to date.
 * Returns ESP_ERR_INVALID_STATE if already started.
 * @param input_queue The queue to publish the decoded input to.
 * @param events The event group to update.
 * @return The error code of the operation.
 */
esp_err_t radio_task_start(QueueHandle_t input_queue, EventGroupHandle_t events);

#endif /* RADIO_TASK_H */
