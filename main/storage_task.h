#ifndef STORAGE_TASK_H
#define STORAGE_TASK_H

#include "sequence.h"
#include "esp_err.h"

/*
 * Starts the task that writes the sequence to NVS, so callers never block on
 * flash. Requires NVS flash to be initialized.
 * Returns ESP_ERR_INVALID_STATE if already started.
 */
esp_err_t storage_task_start(void);

/*
 * Copies the sequence and wakes the storage task to save it; returns at once.
 * Requests made before the save starts collapse into one save of the newest copy.
 * Returns ESP_ERR_INVALID_STATE if the task was not started.
 */
esp_err_t storage_task_request_save(const sequence_t *sequence);

#endif /* STORAGE_TASK_H */
