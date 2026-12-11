#ifndef MONITOR_TASK_H
#define MONITOR_TASK_H

#include "esp_err.h"

/**
 * @brief Starts the task that logs the angle and pulse of every joint whenever one of them changes.
 * 
 * @details The monitor task periodically queries the control task for the current joint states
 *          and logs them if they have changed since the last query. The log format is a single 
 *          line with all joint states, formatted as "name angle deg (pulse us)" for each joint, 
 *          separated by " | ".
 * 
 *          Requires the control task to be started first.
 *          Returns ESP_ERR_INVALID_STATE if already started.
 */
esp_err_t monitor_task_start(void);

#endif /* MONITOR_TASK_H */
