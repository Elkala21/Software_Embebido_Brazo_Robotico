#include "rc_input.h"
#include "crsf.h"
#include "esp_err.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>

/* 5 %: covers the few tens of counts a released gimbal settles away from center */
#define AXIS_DEAD_ZONE          0.05f
#define AXIS_HALF_RANGE         ((float)(CRSF_CHANNEL_MAX - CRSF_CHANNEL_MIN) / 2.0f)

/* Thresholds halfway between positions, as far as possible from every resting value */
#define SWITCH_LOW_MAX          ((CRSF_CHANNEL_MIN + CRSF_CHANNEL_MID) / 2)
#define SWITCH_HIGH_MIN         ((CRSF_CHANNEL_MID + CRSF_CHANNEL_MAX) / 2)

/* AETR: default channel order of EdgeTX models (aileron, elevator, throttle, rudder) */
static const size_t axis_channels[RC_AXIS_COUNT] = {
    [RC_AXIS_RIGHT_X] = 0,
    [RC_AXIS_RIGHT_Y] = 1,
    [RC_AXIS_LEFT_Y]  = 2,
    [RC_AXIS_LEFT_X]  = 3,
};

/* Index 4 (CH5) is reserved by ExpressLRS as the arm switch, so switches start at 5 */
static const size_t switch_channels[RC_SWITCH_COUNT] = {
    [RC_SWITCH_SA] = 5,
    [RC_SWITCH_SB] = 6,
    [RC_SWITCH_SC] = 7,
    [RC_SWITCH_SD] = 8,
};

static float normalize_axis(uint16_t raw)
{
    float value = ((float)raw - (float)CRSF_CHANNEL_MID) / AXIS_HALF_RANGE;
    value = fminf(fmaxf(value, -1.0f), 1.0f);

    if (fabsf(value) < AXIS_DEAD_ZONE) {
        return 0.0f;
    }

    /* Rescaled so the output grows from 0 at the dead zone edge instead of jumping */
    return copysignf((fabsf(value) - AXIS_DEAD_ZONE) / (1.0f - AXIS_DEAD_ZONE), value);
}

static rc_switch_pos_t decode_switch(uint16_t raw)
{
    if (raw < SWITCH_LOW_MAX) {
        return RC_SWITCH_POS_LOW;
    }

    if (raw > SWITCH_HIGH_MIN) {
        return RC_SWITCH_POS_HIGH;
    }

    return RC_SWITCH_POS_MID;
}

esp_err_t rc_input_decode(const crsf_channels_t *channels, rc_input_t *input)
{
    if ((channels == NULL) || (input == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    for (rc_axis_t axis_i = 0; axis_i < RC_AXIS_COUNT; axis_i++) {
        input->axes[axis_i] = normalize_axis(channels->values[axis_channels[axis_i]]);
    }

    for (rc_switch_t switch_i = 0; switch_i < RC_SWITCH_COUNT; switch_i++) {
        input->switches[switch_i] = decode_switch(channels->values[switch_channels[switch_i]]);
    }

    return ESP_OK;
}
