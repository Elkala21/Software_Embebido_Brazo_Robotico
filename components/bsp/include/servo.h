#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>
#include "esp_err.h"

/*
 * Accepted pulse range: wider than the MG995 nominal 1000-2000 us so the real
 * end stops can be found during characterization. Per-joint limits are
 * enforced above this layer.
 */
#define SERVO_PULSE_MIN_US  500
#define SERVO_PULSE_MAX_US  2500

/** @brief Enumeration of the servos in the robotic arm. */
typedef enum {
    SERVO_BASE,                         ///< ID = 0
    SERVO_SHOULDER,                     ///< ID = 1
    SERVO_ELBOW,                        ///< ID = 2
    SERVO_WRIST_PITCH,                  ///< ID = 3
    SERVO_WRIST_ROLL,                   ///< ID = 4
    SERVO_GRIPPER,                      ///< ID = 5
    SERVO_COUNT,                        /** Total number of servos in the robotic arm, used for iteration and validation. */
} servo_id_t;

/*
 * Safe to call more than once: returns ESP_OK if already initialized.
 * Outputs start without pulses, so the servos stay still until the first
 * servo_set_pulse_us() call.
 */
esp_err_t servo_init(void);

/** 
 * @brief Sets the pulse width for a specific servo.
 * @param servo The ID of the servo to set.
 * @param pulse_us The pulse width in microseconds.
 * @return The error code of the operation.
 */
esp_err_t servo_set_pulse_us(servo_id_t servo, uint16_t pulse_us);

#endif /* SERVO_H */
