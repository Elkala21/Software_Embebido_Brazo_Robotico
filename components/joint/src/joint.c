#include "joint.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief Check if the joint configuration is valid
 * @param config The joint configuration to check
 * @return true if the configuration is valid, false otherwise
 */
static bool is_valid_config(const joint_config_t *config)
{
    return (config->min_deg < config->max_deg) && (config->pulse_at_min_us != config->pulse_at_max_us);
}

/**
 * @brief Clamp a degree value within the joint's configured range
 * @param config The joint configuration
 * @param deg The degree value to clamp
 * @param clamped_deg Pointer to store the clamped degree value
 * @return JOINT_OK on success, or an error code on failure
 */
joint_err_t joint_clamp_deg(const joint_config_t *config, float deg, float *clamped_deg)
{
    // Check for NULL pointers and NaN values
    if ((config == NULL) || (clamped_deg == NULL) || (isnan(deg) == true)) {
        return JOINT_ERR_INVALID_ARG;
    }

    // Check if the joint configuration is valid
    if (is_valid_config(config) == false) {
        return JOINT_ERR_INVALID_ARG;
    }

    // Clamp the degree value within the configured range
    *clamped_deg = fminf(fmaxf(deg, config->min_deg), config->max_deg);

    return JOINT_OK;
}

joint_err_t joint_deg_to_pulse_us(const joint_config_t *config, float deg, uint16_t *pulse_us)
{
    // Check for NULL pointers and NaN values
    if (pulse_us == NULL) {
        return JOINT_ERR_INVALID_ARG;
    }

    float clamped_deg;
    joint_err_t err = joint_clamp_deg(config, deg, &clamped_deg); // Clamp the degree value within the configured range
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
