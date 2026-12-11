#ifndef RC_INPUT_H
#define RC_INPUT_H

#include "crsf.h"

/** @brief Enumerate the possible error codes for RC input operations */
typedef enum {
    RC_INPUT_OK,
    RC_INPUT_ERR_INVALID_ARG,
} rc_input_err_t;

/** @brief Enumerate the available RC axes */
typedef enum {
    RC_AXIS_LEFT_X,
    RC_AXIS_LEFT_Y,
    RC_AXIS_RIGHT_X,
    RC_AXIS_RIGHT_Y,
    RC_AXIS_COUNT,
} rc_axis_t;

/** @brief Enumerate the available RC switches */
typedef enum {
    RC_SWITCH_SA,
    RC_SWITCH_SB,
    RC_SWITCH_SC,
    RC_SWITCH_SD,
    RC_SWITCH_SE,
    RC_SWITCH_COUNT,
} rc_switch_t;

/** @brief Enumerate the available RC knobs */
typedef enum {
    RC_KNOB_S1,
    RC_KNOB_COUNT,
} rc_knob_t;

/** @brief Enumerate the possible positions of an RC switch */
typedef enum {
    RC_SWITCH_POS_LOW,
    RC_SWITCH_POS_MID,
    RC_SWITCH_POS_HIGH,
} rc_switch_pos_t;

/** @brief Represents the decoded state of the RC input, with axes normalized to [-1.0, 1.0] and switches/knobs represented as enumerated values. */
typedef struct {
    float           axes[RC_AXIS_COUNT];                            /* -1.0 to 1.0, exactly 0 inside the dead zone or
                                                                    while the other axis of the stick dominates */
    rc_switch_pos_t switches[RC_SWITCH_COUNT];
    float           knobs[RC_KNOB_COUNT];                           /* -1.0 to 1.0, no dead zone */
} rc_input_t; 

/** 
 * @brief Decodes the CRSF channels into a structured RC input state.
 * @param channels The raw CRSF channels to decode.
 * @param input The decoded RC input state.
 * @return The error code of the operation.
 */
rc_input_err_t rc_input_decode(const crsf_channels_t *channels, rc_input_t *input);

#endif /* RC_INPUT_H */
