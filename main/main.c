#include "bsp.h"
#include "rc_input.h"
#include "radio_task.h"
#include "storage_task.h"
#include "control_task.h"
#include "monitor_task.h"
#include "display_task.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include <stddef.h>

/* Size of input queue is kept at 1 to keep only the newest input, never a backlog of old ones */
#define INPUT_QUEUE_LENGTH          1

/*
 * A partition that is full or was written by a newer NVS version cannot be
 * mounted; erasing it is the only recovery, at the cost of the stored data.
 */
static esp_err_t nvs_init(void)
{
    esp_err_t err = nvs_flash_init();
    if ((err != ESP_ERR_NVS_NO_FREE_PAGES) && (err != ESP_ERR_NVS_NEW_VERSION_FOUND)) {
        return err; // Error is not recoverable, partition is absent or damaged, return it;
    }

    // NVS partition was truncated or a new NVS version was found, attempt erase, then try again
    err = nvs_flash_erase();
    if (err != ESP_OK) return err;

    return nvs_flash_init();
}

void app_main(void)
{
    // Initialize NVS and the board support package (BSP) before starting tasks that require them.
    ESP_ERROR_CHECK(nvs_init());
    ESP_ERROR_CHECK(bsp_init());

    QueueHandle_t input_queue = xQueueCreate(INPUT_QUEUE_LENGTH, sizeof(rc_input_t));
    EventGroupHandle_t events = xEventGroupCreate();
    if ((input_queue == NULL) || (events == NULL)) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    ESP_ERROR_CHECK(radio_task_start(input_queue, events));
    ESP_ERROR_CHECK(storage_task_start());
    ESP_ERROR_CHECK(control_task_start(input_queue, events));
    ESP_ERROR_CHECK(monitor_task_start());
    ESP_ERROR_CHECK(display_task_start());
}
