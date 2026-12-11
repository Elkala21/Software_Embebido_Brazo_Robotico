#include "storage_task.h"
#include "sequence.h"
#include "sequence_store.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <stdbool.h>
#include <stddef.h>

/* 4096 bytes: the NVS write path needs a few KB of stack */
#define STORAGE_TASK_STACK_SIZE     4096
/* Below the control task: a flash write may take a while, the servos must not wait for it */
#define STORAGE_TASK_PRIORITY       2

static const char *TAG = "storage";

static bool started = false;                    // Flag to indicate if the storage task has been started
static TaskHandle_t task_handle = NULL;         // Handle for the storage task, used for notifications

/* Newest sequence to save, shared with the requesting task under pending_mutex */
static sequence_t pending;
static SemaphoreHandle_t pending_mutex = NULL;
/* Copy taken by the storage task, so the mutex is not held during the flash write */
static sequence_t to_save;

/** 
 * @brief Main task for handling storage updates 
 * @details This task waits for save requests, copies the pending sequence, and saves it to NVS.
 *          If the save fails, it logs an error and continues to the next request.
 */
static void storage_task(void *arg)
{
    (void)arg;

    while (1) {
        /* pdTRUE clears the count: several requests before this point cause one save */
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        (void)xSemaphoreTake(pending_mutex, portMAX_DELAY);
        to_save = pending;
        (void)xSemaphoreGive(pending_mutex);

        // Save the sequence to NVS; if it fails, log an error and continue to the next request
        esp_err_t err = sequence_store_save(&to_save);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Sequence save failed: %s", esp_err_to_name(err));
            continue;
        }

        ESP_LOGI(TAG, "Sequence saved to NVS");
    }
}

esp_err_t storage_task_start(void)
{
    // Check if the storage task has already been started; if so, return an error indicating invalid state
    if (started == true) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Created only once: a failed task creation below keeps it for the next attempt */
    if (pending_mutex == NULL) {
        pending_mutex = xSemaphoreCreateMutex();
    }

    // Check if the mutex was created successfully; if not, return an error indicating no memory
    if (pending_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    // Create the storage task with the specified stack size and priority; if it fails, return an error indicating no memory
    if (xTaskCreate(storage_task, "storage", STORAGE_TASK_STACK_SIZE, NULL, STORAGE_TASK_PRIORITY, &task_handle) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    // Set the started flag to true to indicate that the storage task has been successfully started
    started = true;
    return ESP_OK;
}

esp_err_t storage_task_request_save(const sequence_t *sequence)
{
    // Check if the storage task has been started; if not, return an error indicating invalid state
    if (started == false) {
        return ESP_ERR_INVALID_STATE;
    }

    // Check if the provided sequence pointer is NULL; if so, return an error indicating invalid argument
    if (sequence == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    // Copy the provided sequence into the pending sequence under the protection of the mutex, then notify the storage task to perform the save operation
    (void)xSemaphoreTake(pending_mutex, portMAX_DELAY);
    pending = *sequence;
    (void)xSemaphoreGive(pending_mutex);

    // Notify the storage task to perform the save operation; this will wake the task if it is waiting for a notification
    (void)xTaskNotifyGive(task_handle);
    return ESP_OK;
}
