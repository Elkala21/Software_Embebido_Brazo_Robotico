#include "switch_gesture.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/** @brief Check if the configuration is valid */
static bool is_valid_config(const switch_gesture_config_t *config)
{
    // The click_max_ms must be less than both hold times, and all times must be greater than zero.
    if ((config->click_max_ms == 0U) || (config->double_gap_ms == 0U)) {
        return false;
    }

    // The hold times must be greater than zero.
    return (config->click_max_ms < config->hold_ms) && (config->click_max_ms < config->both_hold_ms);
}

/* Unsigned subtraction stays correct when now_ms wraps around */
static uint32_t elapsed_ms(uint32_t now_ms, uint32_t since_ms)
{
    return now_ms - since_ms;
}

/** @brief Determine which buttons are currently pressed */
static uint8_t buttons_down(bool a_pressed, bool b_pressed)
{
    uint8_t down = SWITCH_GESTURE_NONE;

    if (a_pressed == true) {
        down |= SWITCH_GESTURE_A;
    }

    if (b_pressed == true) {
        down |= SWITCH_GESTURE_B;
    }

    return down;
}

/** @brief Report a gesture event */
static void report(switch_gesture_event_t *event, switch_gesture_event_kind_t kind, uint8_t buttons)
{
    event->kind    = kind;
    event->buttons = (switch_gesture_buttons_t)buttons;
}

/** @brief Transition the detector to the idle state */
static void go_idle(switch_gesture_t *detector)
{
    detector->state         = SWITCH_GESTURE_STATE_IDLE;
    detector->chord         = SWITCH_GESTURE_NONE;
    detector->previous_down = SWITCH_GESTURE_NONE;
    detector->pending_click = SWITCH_GESTURE_NONE;
    detector->second_press  = false;
    detector->hold_reported = false;
}

/** @brief Start a new button press */
static void start_press(switch_gesture_t *detector, uint8_t down, uint32_t now_ms, bool second_press)
{
    detector->state          = SWITCH_GESTURE_STATE_PRESSED;
    detector->chord          = down;
    detector->previous_down  = down;
    detector->second_press   = second_press;
    detector->hold_reported  = false;
    detector->press_start_ms = now_ms;
    detector->both_start_ms  = now_ms;
}

/** @brief Check if a hold event should be reported */
static void check_hold(switch_gesture_t *detector, uint8_t down, uint32_t now_ms, switch_gesture_event_t *event)
{
    const switch_gesture_config_t *config = &detector->config;

    if ((down == SWITCH_GESTURE_BOTH) && (elapsed_ms(now_ms, detector->both_start_ms) >= config->both_hold_ms)) {
        report(event, SWITCH_GESTURE_EVENT_HOLD, SWITCH_GESTURE_BOTH);
        detector->hold_reported = true;
        detector->pending_click = SWITCH_GESTURE_NONE;
        return;
    }

    /* Once both buttons took part, only the both-buttons hold can be reported */
    if (detector->chord == SWITCH_GESTURE_BOTH) {
        return;
    }

    if (elapsed_ms(now_ms, detector->press_start_ms) >= config->hold_ms) {
        report(event, SWITCH_GESTURE_EVENT_HOLD, detector->chord);
        detector->hold_reported = true;
        detector->pending_click = SWITCH_GESTURE_NONE;
    }
}

/** @brief Finish a button press */
static void finish_press(switch_gesture_t *detector, uint32_t now_ms, switch_gesture_event_t *event)
{
    bool was_click = (detector->hold_reported == false) &&
                     (elapsed_ms(now_ms, detector->press_start_ms) < detector->config.click_max_ms);
    uint8_t chord = detector->chord;
    uint8_t pending_click = detector->pending_click;
    bool second_press = detector->second_press;

    go_idle(detector);

    if (was_click == false) {
        return;
    }

    if ((second_press == true) && (pending_click == chord)) {
        report(event, SWITCH_GESTURE_EVENT_DOUBLE_CLICK, chord);
        return;
    }

    detector->state         = SWITCH_GESTURE_STATE_WAIT_SECOND;
    detector->pending_click = chord;
    detector->release_ms    = now_ms;
}

/** @brief Update the idle state */
static void update_idle(switch_gesture_t *detector, uint8_t down, uint32_t now_ms)
{
    if (down == SWITCH_GESTURE_NONE) {
        return;
    }

    start_press(detector, down, now_ms, false);
}

/** @brief Update the pressed state */
static void update_pressed(switch_gesture_t *detector, uint8_t down, uint32_t now_ms, switch_gesture_event_t *event)
{
    if ((down == SWITCH_GESTURE_BOTH) && (detector->previous_down != SWITCH_GESTURE_BOTH)) {
        detector->both_start_ms = now_ms;
    }

    detector->chord         |= down;
    detector->previous_down  = down;

    if (down == SWITCH_GESTURE_NONE) {
        finish_press(detector, now_ms, event);
        return;
    }

    if (detector->hold_reported == true) {
        return;
    }

    check_hold(detector, down, now_ms, event);
}

/** @brief Update the wait for second press state */
static void update_wait_second(switch_gesture_t *detector, uint8_t down, uint32_t now_ms, switch_gesture_event_t *event)
{
    if (down != SWITCH_GESTURE_NONE) {
        start_press(detector, down, now_ms, true);
        return;
    }

    if (elapsed_ms(now_ms, detector->release_ms) < detector->config.double_gap_ms) {
        return;
    }

    report(event, SWITCH_GESTURE_EVENT_CLICK, detector->pending_click);
    go_idle(detector);
}

/** @brief Initialize the switch gesture detector */
switch_gesture_err_t switch_gesture_init(switch_gesture_t *detector, const switch_gesture_config_t *config)
{
    if ((detector == NULL) || (config == NULL)) {
        return SWITCH_GESTURE_ERR_INVALID_ARG;
    }

    if (is_valid_config(config) == false) {
        return SWITCH_GESTURE_ERR_INVALID_ARG;
    }

    memset(detector, 0, sizeof(*detector));
    detector->config = *config;
    go_idle(detector);
    return SWITCH_GESTURE_OK;
}

switch_gesture_err_t switch_gesture_update(switch_gesture_t *detector, bool a_pressed, bool b_pressed,
                                           uint32_t now_ms, switch_gesture_event_t *event)
{
    if ((detector == NULL) || (event == NULL)) {
        return SWITCH_GESTURE_ERR_INVALID_ARG;
    }

    report(event, SWITCH_GESTURE_EVENT_NONE, SWITCH_GESTURE_NONE);
    uint8_t down = buttons_down(a_pressed, b_pressed);

    if (detector->state == SWITCH_GESTURE_STATE_IDLE) {
        update_idle(detector, down, now_ms);
        return SWITCH_GESTURE_OK;
    }

    if (detector->state == SWITCH_GESTURE_STATE_PRESSED) {
        update_pressed(detector, down, now_ms, event);
        return SWITCH_GESTURE_OK;
    }

    update_wait_second(detector, down, now_ms, event);
    return SWITCH_GESTURE_OK;
}
