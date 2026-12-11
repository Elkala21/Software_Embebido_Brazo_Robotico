#ifndef DISPLAY_TASK_H
#define DISPLAY_TASK_H

#include "esp_err.h"

/**
 * @brief Starts the task that shows the mode, the selected sequence steps and the joint angles on the OLED.
 * 
 * @details Requires bsp_init and the control task first.
 *          Returns ESP_ERR_INVALID_STATE if already started.
 */
esp_err_t display_task_start(void);

#endif /* DISPLAY_TASK_H */
