#include "rc_input.h"
#include "crsf.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>

/* 5 %: covers the few tens of counts a released gimbal settles away from center */
#define AXIS_DEAD_ZONE          0.05f
#define AXIS_HALF_RANGE         ((float)(CRSF_CHANNEL_MAX - CRSF_CHANNEL_MIN) / 2.0f)
/*
 * Cross-axis dead zone: each axis loses 30 % of the other axis of its stick.
 * Empirical value to tune on the arm: a thumb pushing one axis drifts the
 * other one by up to about a third of the push.
 */
#define AXIS_CROSS_DEAD_ZONE    0.3f

/** @brief Enum for stick types */
typedef enum {
    STICK_LEFT,
    STICK_RIGHT,
    STICK_COUNT,
} stick_t;

/** @brief Structure for stick axes configuration */
typedef struct {
    rc_axis_t x;
    rc_axis_t y;
} stick_axes_t;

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

/* Index 4 (CH5): ExpressLRS sends it as a 2-position channel, which fits the 2-position SE */
static const size_t switch_channels[RC_SWITCH_COUNT] = {
    [RC_SWITCH_SA] = 5,
    [RC_SWITCH_SB] = 6,
    [RC_SWITCH_SC] = 7,
    [RC_SWITCH_SD] = 8,
    [RC_SWITCH_SE] = 4,
};

/** @brief Array of knob channels */
static const size_t knob_channels[RC_KNOB_COUNT] = {
    [RC_KNOB_S1] = 9,
};

/** @brief Array of stick axes configurations */
static const stick_axes_t sticks[STICK_COUNT] = {
    [STICK_LEFT]  = { .x = RC_AXIS_LEFT_X,  .y = RC_AXIS_LEFT_Y },
    [STICK_RIGHT] = { .x = RC_AXIS_RIGHT_X, .y = RC_AXIS_RIGHT_Y },
};

/**
 * @brief Normalizes the value of a channel based on its raw value
 * @param raw The raw value of the channel
 * @return The normalized value of the channel
 */
static float normalize_channel(uint16_t raw)
{
    float value = ((float)raw - (float)CRSF_CHANNEL_MID) / AXIS_HALF_RANGE;
    return fminf(fmaxf(value, -1.0f), 1.0f);
}

/**
 * @brief Normalizes the value of an axis based on its raw value
 * @param raw The raw value of the axis
 * @return The normalized value of the axis
 */
static float normalize_axis(uint16_t raw)
{
    float value = normalize_channel(raw);

    if (fabsf(value) < AXIS_DEAD_ZONE) {
        return 0.0f;
    }

    /* Rescaled so the output grows from 0 at the dead zone edge instead of jumping */
    return copysignf((fabsf(value) - AXIS_DEAD_ZONE) / (1.0f - AXIS_DEAD_ZONE), value);
}

/*
 * Not rescaled afterwards on purpose: a single-axis push passes unchanged and
 * a diagonal push keeps both axes, only slower. Returns exactly 0 when the
 * other axis dominates.
 */
static float remove_cross_axis(float axis, float other_axis)
{
    float magnitude = fmaxf(fabsf(axis) - (AXIS_CROSS_DEAD_ZONE * fabsf(other_axis)), 0.0f);
    return copysignf(magnitude, axis);
}

/* Both axes are computed from the original pair, so the order of the two does not matter */
static void apply_cross_dead_zone(float axes[RC_AXIS_COUNT], const stick_axes_t *stick)
{
    float x = axes[stick->x];
    float y = axes[stick->y];

    axes[stick->x] = remove_cross_axis(x, y);
    axes[stick->y] = remove_cross_axis(y, x);
}

/**
 * @brief Decodes the position of a switch based on its raw value
 * @param raw The raw value of the switch channel
 * @return The decoded position of the switch
 */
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

rc_input_err_t rc_input_decode(const crsf_channels_t *channels, rc_input_t *input)
{
    if ((channels == NULL) || (input == NULL)) {
        return RC_INPUT_ERR_INVALID_ARG;
    }

    for (rc_axis_t axis_i = 0; axis_i < RC_AXIS_COUNT; axis_i++) {
        input->axes[axis_i] = normalize_axis(channels->values[axis_channels[axis_i]]);
    }

    for (stick_t stick_i = 0; stick_i < STICK_COUNT; stick_i++) {
        apply_cross_dead_zone(input->axes, &sticks[stick_i]);
    }

    for (rc_switch_t switch_i = 0; switch_i < RC_SWITCH_COUNT; switch_i++) {
        input->switches[switch_i] = decode_switch(channels->values[switch_channels[switch_i]]);
    }

    /* No dead zone: a knob stays wherever it is left, so it has no rest position to filter */
    for (rc_knob_t knob_i = 0; knob_i < RC_KNOB_COUNT; knob_i++) {
        input->knobs[knob_i] = normalize_channel(channels->values[knob_channels[knob_i]]);
    }

    return RC_INPUT_OK;
}
