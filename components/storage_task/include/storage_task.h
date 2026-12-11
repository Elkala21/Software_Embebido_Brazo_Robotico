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

/** 
 * @brief Requests the storage task to save a sequence.
 * @param sequence The sequence to save.
 * @return The error code of the operation.
 */
esp_err_t storage_task_request_save(const sequence_t *sequence);

#endif /* STORAGE_TASK_H */
