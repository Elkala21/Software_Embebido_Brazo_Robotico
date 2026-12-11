#include "display_task.h"
#include "control_task.h"
#include "display.h"
#include "servo.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

/* 4096 bytes: snprintf with the joint lines needs a deep stack */
#define DISPLAY_TASK_STACK_SIZE     4096
/* Lowest app priority, like the monitor: the screen must never delay the radio or the servos */
#define DISPLAY_TASK_PRIORITY       1

/* 200 ms: 5 refreshes per second follow the arm, and each frame takes ~25 ms of I2C */
#define DISPLAY_PERIOD_MS           200
#define DISPLAY_LINE_SIZE           (DISPLAY_LINE_CHARS + 1)
#define JOINTS_PER_LINE             3

/** @brief Types of display lines */
typedef enum {
    LINE_MODE,
    LINE_LOCAL_STEP,
    LINE_NVS_STEP,
    LINE_ROUTINE,
    LINE_JOINTS_FIRST,
    LINE_JOINTS_SECOND,
} display_line_t;

/** @brief Structure for a display frame */
typedef struct {
    char text[DISPLAY_LINE_COUNT][DISPLAY_LINE_SIZE];
} frame_t;

/** @brief Array of mode names */
static const char *const mode_names[] = {
    [CONTROL_MODE_NO_LINK]     = "NO LINK",
    [CONTROL_MODE_MANUAL]      = "MANUAL",
    [CONTROL_MODE_PROGRAMMING] = "PROGRAMMING",
    [CONTROL_MODE_ROUTINE]     = "ROUTINE",
};

/** @brief Array of joint letters */
static const char joint_letters[SERVO_COUNT] = {
    [SERVO_BASE]        = 'B',
    [SERVO_SHOULDER]    = 'S',
    [SERVO_ELBOW]       = 'E',
    [SERVO_WRIST_PITCH] = 'P',
    [SERVO_WRIST_ROLL]  = 'R',
    [SERVO_GRIPPER]     = 'G',
};

/** @brief Tag for logging */
static const char *TAG = "display";

/** @brief Flag indicating if the display task has started */
static bool started = false;

/** 
 * @brief Get the content string for a step based on its usage 
 * @param used The usage flag of the NVS or local index [i]
 * @return The content string
 */
static const char *step_content(bool used)
{
    if (used == true) {
        return "used";
    }

    return "empty";
}

/** 
 * @brief Get the direction string for the routine 
 * @param forward The forward direction indicator flag. False means backward.
 * @return The direction string
 */
static const char *routine_direction(bool forward)
{
    if (forward == true) {
        return "forward";
    }

    return "backward";
}

/** 
 * @brief Get the label for the routine 
 * @param status The control status
 * @return The label string
 */
static const char *routine_label(const control_status_t *status)
{
    if (status->mode != CONTROL_MODE_ROUTINE) {
        return "Next run";
    }

    if (status->routine_looping == true) {
        return "Looping";
    }

    return "Running";
}

/** 
 * @brief Format the joint positions for display 
 * @param line The line to format
 * @param states The joint states
 * @param first The first joint to format
 */
static void format_joints(char *line, const control_joint_state_t *states, servo_id_t first)
{
    size_t length = 0;
    line[0] = '\0';

    // Format the joint positions for the specified range of joints and append them to the line buffer. Each joint is represented by its letter and angle in degrees, rounded to the nearest integer.
    for (servo_id_t servo_i = first; servo_i < (first + JOINTS_PER_LINE); servo_i++) {
        int written = snprintf(&line[length], DISPLAY_LINE_SIZE - length, "%c%3ld ",
                               joint_letters[servo_i], lroundf(states[servo_i].angle_deg));
        if ((written < 0) || ((size_t)written >= (DISPLAY_LINE_SIZE - length))) {
            return;
        }

        length += (size_t)written;
    }
}

/** 
 * @brief Build a display frame using the format joints, step content, and routine direction functions
 * @param frame The frame to build
 * @param status The control status
 * @param states The joint states
 */
static void build_frame(frame_t *frame, const control_status_t *status, const control_joint_state_t *states)
{
    memset(frame, 0, sizeof(*frame));

    //Se usa snprintf con un cast a (void) para ignorar el valor de retorno, ya que no se necesita verificar la longitud escrita en este caso.
    //snprintf limita la cantidad de caracteres escritos en el buffer, evitando desbordamientos y asegurando que la cadena resultante esté correctamente terminada en nulo.
    (void)snprintf(frame->text[LINE_MODE], DISPLAY_LINE_SIZE, "%s", mode_names[status->mode]);
    (void)snprintf(frame->text[LINE_LOCAL_STEP], DISPLAY_LINE_SIZE, "Local[%u] %s",
                   (unsigned int)status->local_index, step_content(status->local_used));
    (void)snprintf(frame->text[LINE_NVS_STEP], DISPLAY_LINE_SIZE, "NVS[%u]   %s",
                   (unsigned int)status->nvs_index, step_content(status->nvs_used));
    (void)snprintf(frame->text[LINE_ROUTINE], DISPLAY_LINE_SIZE, "%s: %s",
                   routine_label(status), routine_direction(status->routine_forward));
    format_joints(frame->text[LINE_JOINTS_FIRST], states, SERVO_BASE);
    format_joints(frame->text[LINE_JOINTS_SECOND], states, SERVO_WRIST_PITCH);
}

/** 
 * @brief Report the result of a display operation
 * @param err The error code
 * @param display_ok Pointer to the display status flag
 */
static void report_result(esp_err_t err, bool *display_ok)
{
    bool ok = (err == ESP_OK);

    if (ok == *display_ok) {
        return;
    }

    *display_ok = ok;

    if (ok == true) {
        ESP_LOGI(TAG, "Display responding");
        return;
    }

    ESP_LOGW(TAG, "Display not responding: %s", esp_err_to_name(err));
}

/** 
 * @brief Show a display frame by writing its lines to the OLED
 * @param frame The frame to show
 * @return ESP_OK if successful, or an error code otherwise
 */
static esp_err_t show_frame(const frame_t *frame)
{
    const char *lines[DISPLAY_LINE_COUNT];
    for (size_t line_i = 0; line_i < DISPLAY_LINE_COUNT; line_i++) {
        lines[line_i] = frame->text[line_i];
    }

    return display_write_lines(lines);
}

/** 
 * @brief Main task for handling OLED display updates 
 */
static void display_task(void *arg)
{
    (void)arg;

    frame_t shown = {0};
    frame_t next;
    bool display_ok = true;
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DISPLAY_PERIOD_MS)); //Refresh OLED every DISPLAY_PERIOD_MS milliseconds 
        //xTaskDelayUntil with a (void) cast to ignore the return value is preferred over vTaskDelay to maintain a consistent refresh period, 
        //even if the task is delayed for some reason.

        control_status_t status;
        control_joint_state_t states[SERVO_COUNT];

        // If the control task fails to provide the current status or joint states, skip this iteration and try again in the next cycle.
        if ((control_task_get_status(&status) != ESP_OK) || (control_task_get_states(states) != ESP_OK)) {
            continue;
        }

        build_frame(&next, &status, states);

        // If the display is currently OK and the next frame is identical to the last shown frame, skip this iteration to avoid unnecessary updates.
        if ((display_ok == true) && (memcmp(&next, &shown, sizeof(next)) == 0)) {
            continue;
        }

        // If the display is not OK, attempt to show the next frame regardless of whether it differs from the last shown frame, in order to recover from any display issues.
        esp_err_t err = show_frame(&next);
        report_result(err, &display_ok);
        shown = next;
    }
}

esp_err_t display_task_start(void)
{
    if (started == true) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xTaskCreate(display_task, "display", DISPLAY_TASK_STACK_SIZE, NULL, DISPLAY_TASK_PRIORITY, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    started = true;
    return ESP_OK;
}
