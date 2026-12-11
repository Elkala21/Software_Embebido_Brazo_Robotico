#ifndef SWITCH_GESTURE_H
#define SWITCH_GESTURE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SWITCH_GESTURE_OK,
    SWITCH_GESTURE_ERR_INVALID_ARG,
} switch_gesture_err_t;

/* Bit mask: SWITCH_GESTURE_BOTH is A and B pressed together */
typedef enum {
    SWITCH_GESTURE_NONE = 0,
    SWITCH_GESTURE_A    = 1U << 0,
    SWITCH_GESTURE_B    = 1U << 1,
    SWITCH_GESTURE_BOTH = SWITCH_GESTURE_A | SWITCH_GESTURE_B,
} switch_gesture_buttons_t;

typedef enum {
    SWITCH_GESTURE_EVENT_NONE,
    SWITCH_GESTURE_EVENT_CLICK,
    SWITCH_GESTURE_EVENT_DOUBLE_CLICK,
    SWITCH_GESTURE_EVENT_HOLD,
} switch_gesture_event_kind_t;

typedef struct {
    switch_gesture_event_kind_t kind;
    switch_gesture_buttons_t    buttons;
} switch_gesture_event_t;

/* Requires every time > 0 and click_max_ms below both hold times */
typedef struct {
    uint32_t click_max_ms;          /* longest press that still counts as a click */
    uint32_t double_gap_ms;         /* longest pause between the two clicks of a double click */
    uint32_t hold_ms;               /* one button held this long is a hold */
    uint32_t both_hold_ms;          /* both buttons held this long is a hold */
} switch_gesture_config_t;

typedef enum {
    SWITCH_GESTURE_STATE_IDLE,
    SWITCH_GESTURE_STATE_PRESSED,
    SWITCH_GESTURE_STATE_WAIT_SECOND,
} switch_gesture_state_t;

/* Caller-owned; fields are private to the component */
typedef struct {
    switch_gesture_config_t config;
    switch_gesture_state_t  state;
    uint8_t                 chord;          /* every button pressed since the press started */
    uint8_t                 previous_down;
    uint8_t                 pending_click;  /* first click of a possible double click */
    bool                    second_press;
    bool                    hold_reported;
    uint32_t                press_start_ms;
    uint32_t                both_start_ms;
    uint32_t                release_ms;
} switch_gesture_t;

/**
 * @brief Initialize a switch gesture detector
 * @param detector The detector to initialize
 * @param config The configuration for the detector
 * @return Error code indicating success or failure
 */
switch_gesture_err_t switch_gesture_init(switch_gesture_t *detector, const switch_gesture_config_t *config);

/**
 * @brief Update the switch gesture detector
 * @param detector The detector to update
 * @param a_pressed Whether button A is currently pressed
 * @param b_pressed Whether button B is currently pressed
 * @param now_ms The current time in milliseconds
 * @param event The event to write (if any)
 * @return Error code indicating success or failure
 */
switch_gesture_err_t switch_gesture_update(switch_gesture_t *detector, bool a_pressed, bool b_pressed,
                                           uint32_t now_ms, switch_gesture_event_t *event);

/**
 * @brief Update the switch gesture detector
 * @param detector The detector to update
 * @param a_pressed Whether button A is currently pressed
 * @param b_pressed Whether button B is currently pressed
 * @param now_ms The current time in milliseconds
 * @param event The event to write (if any)
 * @return Error code indicating success or failure
 */
switch_gesture_err_t switch_gesture_update(switch_gesture_t *detector, bool a_pressed, bool b_pressed,
                                           uint32_t now_ms, switch_gesture_event_t *event);

#endif /* SWITCH_GESTURE_H */
