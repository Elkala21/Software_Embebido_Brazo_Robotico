#ifndef JOINT_H
#define JOINT_H

#include <stdint.h>

/** @brief Enumeration of possible joint error codes. */
typedef enum {
    JOINT_OK,
    JOINT_ERR_INVALID_ARG,
} joint_err_t;

/** 
 * @brief Physical limits of one joint and the servo pulses measured at each limit.
 * @param min_deg The minimum angle in degrees.
 * @param max_deg The maximum angle in degrees.
 * @param pulse_at_min_us The pulse width in microseconds at the minimum angle.
 * @param pulse_at_max_us The pulse width in microseconds at the maximum angle.
 */
typedef struct {
    float       min_deg;
    float       max_deg;
    uint16_t    pulse_at_min_us;
    uint16_t    pulse_at_max_us;
} joint_config_t;

/* Writes deg limited to [min_deg, max_deg]; rejects NaN */
joint_err_t joint_clamp_deg(const joint_config_t *config, float deg, float *clamped_deg);

/* Clamps deg first, so the pulse always lies between the two measured pulses */
joint_err_t joint_deg_to_pulse_us(const joint_config_t *config, float deg, uint16_t *pulse_us);

#endif /* JOINT_H */
