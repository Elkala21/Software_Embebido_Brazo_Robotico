#include "joint.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

static bool is_valid_config(const joint_config_t *config)
{
    return (config->min_deg < config->max_deg) && (config->pulse_at_min_us != config->pulse_at_max_us);
}

joint_err_t joint_clamp_deg(const joint_config_t *config, float deg, float *clamped_deg)
{
    if ((config == NULL) || (clamped_deg == NULL) || (isnan(deg) == true)) {
        return JOINT_ERR_INVALID_ARG;
    }

    if (is_valid_config(config) == false) {
        return JOINT_ERR_INVALID_ARG;
    }

    *clamped_deg = fminf(fmaxf(deg, config->min_deg), config->max_deg);

    return JOINT_OK;
}

joint_err_t joint_deg_to_pulse_us(const joint_config_t *config, float deg, uint16_t *pulse_us)
{
    if (pulse_us == NULL) {
        return JOINT_ERR_INVALID_ARG;
    }

    float clamped_deg;
    joint_err_t err = joint_clamp_deg(config, deg, &clamped_deg);
    if (err != JOINT_OK) return err;

    // The fraction of the range that the clamped degree represents
    // relative to the configured minimum and maximum degrees.
    float fraction = (clamped_deg - config->min_deg) / (config->max_deg - config->min_deg);
    float pulse    = (float)config->pulse_at_min_us
                   + (fraction * ((float)config->pulse_at_max_us - (float)config->pulse_at_min_us));

    /* The clamp keeps pulse between two uint16_t values, so the narrowing is safe */
    *pulse_us = (uint16_t)lroundf(pulse);

    return JOINT_OK;
}
