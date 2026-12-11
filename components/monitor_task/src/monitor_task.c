#include "monitor_task.h"
#include "control_task.h"
#include "servo.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

/* 4096 bytes: snprintf with float formatting needs a deep stack */
#define MONITOR_TASK_STACK_SIZE     4096
/* Lowest app priority: logging must never delay the radio or the servos */
#define MONITOR_TASK_PRIORITY       1

/* 200 ms: five updates per second is readable and still follows a moving joint */
#define MONITOR_PERIOD_MS           200
/* Six "name 123.4 deg (1234 us)" fields with separators fit with margin */
#define MONITOR_LINE_SIZE           256

static const char *TAG = "monitor";

static const char *const joint_names[SERVO_COUNT] = {
    [SERVO_BASE]        = "base",
    [SERVO_SHOULDER]    = "shoulder",
    [SERVO_ELBOW]       = "elbow",
    [SERVO_WRIST_PITCH] = "w.pitch",
    [SERVO_WRIST_ROLL]  = "w.roll",
    [SERVO_GRIPPER]     = "gripper",
};

/// Flag indicating whether the monitor task has been started
static bool started = false;

/** @brief Compares two arrays of joint states and returns true if any of them differ. */
static bool states_differ(const control_joint_state_t *a, const control_joint_state_t *b)
{
    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        if ((a[servo_i].angle_deg != b[servo_i].angle_deg) || (a[servo_i].pulse_us != b[servo_i].pulse_us)) {
            return true;
        }
    }

    return false;
}

/**
 * @brief Logs the current joint states in a single line to the serial monitor.
 * @param states The array of joint states to log.
 */
static void log_states(const control_joint_state_t *states)
{
    char line[MONITOR_LINE_SIZE] = "";
    size_t length = 0;

    // Build a single line with all joint states, formatted as "name angle deg (pulse us)" for each joint, separated by " | ".
    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        /* snprintf instead of sprintf: it never writes past the space left, and a
         * return value that does not fit means the line was cut */
        int written = snprintf(&line[length], sizeof(line) - length, "%s%s %.1f deg (%u us)",
                               (servo_i == 0) ? "" : " | ", joint_names[servo_i],
                               (double)states[servo_i].angle_deg, (unsigned int)states[servo_i].pulse_us);
        // If snprintf returns a value that is negative or greater than or equal to the remaining space, it indicates that the output was truncated. In such a case, we break out of the loop to avoid buffer overflow and log what we have so far.
        if ((written < 0) || ((size_t)written >= (sizeof(line) - length))) {
            break;
        }
    
        length += (size_t)written;
    }

    ESP_LOGI(TAG, "%s", line);
}

/** @brief The monitor task periodically queries the control task for the current joint states and logs them if they have changed since the last query. */
static void monitor_task(void *arg)
{
    (void)arg;

    control_joint_state_t last[SERVO_COUNT] = {0};
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MONITOR_PERIOD_MS));

        control_joint_state_t current[SERVO_COUNT];

        if (control_task_get_states(current) != ESP_OK) {   //Read the current joint states from the control task. If it fails, skip this iteration.
            continue;
        }

        if (states_differ(current, last) == false) {        //If the current joint states are the same as the last logged states, skip this iteration.
            continue;
        }

        log_states(current);                    //Log the current joint states.
        memcpy(last, current, sizeof(last));    //Update the last logged states to the current states for the next iteration.
    }
}

esp_err_t monitor_task_start(void)
{
    if (started == true) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xTaskCreate(monitor_task, "monitor", MONITOR_TASK_STACK_SIZE, NULL, MONITOR_TASK_PRIORITY, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    started = true;
    return ESP_OK;
}
