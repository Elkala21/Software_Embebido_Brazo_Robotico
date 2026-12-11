#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "servo.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** @brief Structure to hold the angle_deg and pulse_us state of a control joint. Used for MANUAL mode. */
typedef struct {
    float       angle_deg;
    uint16_t    pulse_us;
} control_joint_state_t;

/** @brief Enum to represent the different control modes. */
typedef enum {
    CONTROL_MODE_NO_LINK,
    CONTROL_MODE_MANUAL,
    CONTROL_MODE_PROGRAMMING,
    CONTROL_MODE_ROUTINE,
} control_mode_t;

/** @brief Structure to hold the status information of the control task mode, among extra information when set to PROGRAMMING/ROUTINE mode. */
typedef struct {
    control_mode_t  mode;               /* current control mode among: CONTROL_MODE_NO_LINK, CONTROL_MODE_MANUAL, CONTROL_MODE_PROGRAMMING, CONTROL_MODE_ROUTINE */
    size_t          local_index;        /* index of the local entry */
    bool            local_used;         /* indicates if the local entry is used */
    size_t          nvs_index;          /* index of the NVS entry */
    bool            nvs_used;           /* indicates if the NVS entry is used */
    bool            routine_forward;    /* direction of the running routine, or of the next run */
    bool            routine_looping;    /* the running routine goes back and forth until stopped */
} control_status_t;

/** 
 * @brief Starts the periodic task that moves the joints from the sticks, switches and
 * knob. The task first moves every servo to its start position, one at a
 * time. input_queue is the radio task's queue: it is only peeked, never
 * emptied. No joint moves while RADIO_TASK_EVENT_LINK_OK is clear in events.
 * With the SE switch latched, the sticks and SA/SD edit and run the recorded
 * sequence.
 * Requires the storage task to be started first.
 * Returns ESP_ERR_INVALID_STATE if already started.
 * 
 * @param input_queue The queue handle for receiving input data from the radio task.
 * @param events The event group handle for signaling link status.
 */
esp_err_t control_task_start(QueueHandle_t input_queue, EventGroupHandle_t events);

/**
 * @brief Copies the last angle and pulse written to every servo. Safe to call from
 * any task. Before the start position is reached, all values are 0.
 * 
 * @param states_out An array to hold the joint states.
 * @return The error code of the operation.
 * Returns ESP_ERR_INVALID_STATE if the control task was not started.
 */
esp_err_t control_task_get_states(control_joint_state_t states_out[SERVO_COUNT]);

/**
 * @brief Copies the current mode and the selected sequence steps. Safe to call from
 * any task. Returns ESP_ERR_INVALID_STATE if the control task was not started.
 * @param status_out A pointer to the control_status_t structure to populate.
 * @return The error code of the operation.
 */
esp_err_t control_task_get_status(control_status_t *status_out);

#endif /* CONTROL_TASK_H */
