#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "servo.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include <stdint.h>

typedef struct {
    float       angle_deg;
    uint16_t    pulse_us;
} control_joint_state_t;

/*
 * Starts the periodic task that moves the joints from the sticks, switches and
 * knob. The task first moves every servo to its start position, one at a
 * time. input_queue is the radio task's queue: it is only peeked, never
 * emptied. No joint moves while APP_EVENT_LINK_OK is clear in events. With the
 * SE switch latched, the sticks and SA/SD edit and run the recorded sequence.
 * Requires the storage task to be started first.
 * Returns ESP_ERR_INVALID_STATE if already started.
 */
esp_err_t control_task_start(QueueHandle_t input_queue, EventGroupHandle_t events);

/*
 * Copies the last angle and pulse written to every servo. Safe to call from
 * any task. Before the start position is reached, all values are 0.
 * Returns ESP_ERR_INVALID_STATE if the control task was not started.
 */
esp_err_t control_task_get_states(control_joint_state_t states_out[SERVO_COUNT]);

#endif /* CONTROL_TASK_H */
