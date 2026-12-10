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

static bool started = false;
static TaskHandle_t task_handle = NULL;

/* Newest sequence to save, shared with the requesting task under pending_mutex */
static sequence_t pending;
static SemaphoreHandle_t pending_mutex = NULL;
/* Copy taken by the storage task, so the mutex is not held during the flash write */
static sequence_t to_save;

/** 
 * @brief Main task for handling storage updates 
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
    if (started == true) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Created only once: a failed task creation below keeps it for the next attempt */
    if (pending_mutex == NULL) {
        pending_mutex = xSemaphoreCreateMutex();
    }

    if (pending_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(storage_task, "storage", STORAGE_TASK_STACK_SIZE, NULL, STORAGE_TASK_PRIORITY, &task_handle) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    started = true;
    return ESP_OK;
}

esp_err_t storage_task_request_save(const sequence_t *sequence)
{
    if (started == false) {
        return ESP_ERR_INVALID_STATE;
    }

    if (sequence == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Wait forever: the storage task holds it only to copy the sequence */
    (void)xSemaphoreTake(pending_mutex, portMAX_DELAY);
    pending = *sequence;
    (void)xSemaphoreGive(pending_mutex);

    (void)xTaskNotifyGive(task_handle);
    return ESP_OK;
}
