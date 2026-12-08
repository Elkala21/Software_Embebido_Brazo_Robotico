#ifndef MONITOR_TASK_H
#define MONITOR_TASK_H

#include "esp_err.h"

/*
 * Starts the task that logs the angle and pulse of every joint whenever one
 * of them changes. Requires the control task to be started first.
 * Returns ESP_ERR_INVALID_STATE if already started.
 */
esp_err_t monitor_task_start(void);

#endif /* MONITOR_TASK_H */
