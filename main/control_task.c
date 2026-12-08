#include "control_task.h"
#include "app_events.h"
#include "rc_input.h"
#include "servo.h"
#include "joint.h"
#include "esp_err.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 4096 bytes: float math and driver calls with ample margin */
#define CONTROL_TASK_STACK_SIZE     4096
/* Below the radio task, which must drain the UART buffer first */
#define CONTROL_TASK_PRIORITY       4

/* 20 ms: one servo PWM frame, a servo cannot follow faster updates */
#define CONTROL_PERIOD_MS           20
#define CONTROL_PERIOD_S            ((float)CONTROL_PERIOD_MS / 1000.0f)

/* Staggered start: each MG995 draws a current peak (~1-2 A) when it starts moving */
#define SERVO_START_STAGGER_MS      100

/* 60 deg/s: a fifth of the MG995 no-load speed (0.2 s / 60 deg), slow enough to aim by eye */
#define JOINT_SPEED_DEG_S           60.0f

/*
 * Angles on the servo scale 0-180 deg = 500-2500 us, so pulse = 500 + deg * 2000 / 180.
 * A 0-180 deg range is the full servo travel: it sets no physical limit.
 */
#define JOINT_BASE_LIMITS           { .min_deg = 0.0f,  .max_deg = 90.0f,           \
                                      .pulse_at_min_us = 500,  .pulse_at_max_us = 1500 }
#define JOINT_WRIST_ROLL_LIMITS     { .min_deg = 0.0f,  .max_deg = 180.0f,          \
                                      .pulse_at_min_us = 500,  .pulse_at_max_us = 2500 }
#define JOINT_GRIPPER_LIMITS        { .min_deg = 45.0f, .max_deg = 150.0f,          \
                                      .pulse_at_min_us = 1000, .pulse_at_max_us = 2167 }
#define JOINT_SHOULDER_LIMITS       { .min_deg = 30.0f, .max_deg = 60.0f,           \
                                      .pulse_at_min_us = 833,  .pulse_at_max_us = 1167 }
#define JOINT_ELBOW_LIMITS          { .min_deg = 0.0f,  .max_deg = 180.0f,          \
                                      .pulse_at_min_us = 500,  .pulse_at_max_us = 2500 }
#define JOINT_WRIST_PITCH_LIMITS    { .min_deg = 0.0f,  .max_deg = 180.0f,          \
                                      .pulse_at_min_us = 500,  .pulse_at_max_us = 2500 }

/* Kconfig leaves a disabled bool option undefined */
#ifndef CONFIG_ARM_CHARACTERIZATION
#define CONFIG_ARM_CHARACTERIZATION 0
#endif
#define CHARACTERIZATION_ENABLED    (CONFIG_ARM_CHARACTERIZATION == 1)
/* 20 deg/s: slow enough to stop the joint right as it touches its physical stop */
#define CHARACTERIZATION_SPEED_DEG_S 20.0f

typedef struct {
    rc_switch_t     selector;
    rc_switch_pos_t selector_pos;
    rc_axis_t       axis;
    float           speed_deg_s;
    float           start_deg;
    joint_config_t  joint;
} joint_control_t;

typedef struct {
    QueueHandle_t       input_queue;
    EventGroupHandle_t  events;
} control_task_ctx_t;

/*
 * SB picks the left stick joint, SC the right stick joint. The right stick
 * self-centers on both axes, so it drives the joints that hold the arm's
 * weight. The left Y axis (throttle) does not self-center, so it drives the
 * gripper, the only joint that is safe to keep moving until its limit.
 */
static const joint_control_t controls[SERVO_COUNT] = {
    [SERVO_BASE]        = { RC_SWITCH_SB, RC_SWITCH_POS_LOW,  RC_AXIS_LEFT_X,  JOINT_SPEED_DEG_S, 90.0f, JOINT_BASE_LIMITS },
    [SERVO_WRIST_ROLL]  = { RC_SWITCH_SB, RC_SWITCH_POS_MID,  RC_AXIS_LEFT_X,  JOINT_SPEED_DEG_S, 60.0f, JOINT_WRIST_ROLL_LIMITS },
    [SERVO_GRIPPER]     = { RC_SWITCH_SB, RC_SWITCH_POS_HIGH, RC_AXIS_LEFT_Y,  JOINT_SPEED_DEG_S, 90.0f, JOINT_GRIPPER_LIMITS },
    [SERVO_SHOULDER]    = { RC_SWITCH_SC, RC_SWITCH_POS_LOW,  RC_AXIS_RIGHT_Y, JOINT_SPEED_DEG_S, 60.0f, JOINT_SHOULDER_LIMITS },
    [SERVO_ELBOW]       = { RC_SWITCH_SC, RC_SWITCH_POS_MID,  RC_AXIS_RIGHT_Y, JOINT_SPEED_DEG_S, 125.0f, JOINT_ELBOW_LIMITS },
    [SERVO_WRIST_PITCH] = { RC_SWITCH_SC, RC_SWITCH_POS_HIGH, RC_AXIS_RIGHT_Y, JOINT_SPEED_DEG_S, 135.0f, JOINT_WRIST_PITCH_LIMITS },
};

/* The whole servo pulse range on a 0-180 deg scale, the same for every joint */
static const joint_config_t characterization_joint = {
    .min_deg         = 0.0f,
    .max_deg         = 180.0f,
    .pulse_at_min_us = SERVO_PULSE_MIN_US,
    .pulse_at_max_us = SERVO_PULSE_MAX_US,
};

static const char *TAG = "control";

static bool started = false;
static control_task_ctx_t ctx;
static float positions_deg[SERVO_COUNT];
/* A joint moves only after its axis was seen at rest while selected */
static bool armed[SERVO_COUNT];

/* Copy of what was written to the servos, shared with other tasks under states_mutex */
static control_joint_state_t states[SERVO_COUNT];
static SemaphoreHandle_t states_mutex = NULL;

static const joint_config_t *active_joint(servo_id_t servo)
{
    if (CHARACTERIZATION_ENABLED == true) {
        return &characterization_joint;
    }

    return &controls[servo].joint;
}

static float active_speed_deg_s(servo_id_t servo)
{
    if (CHARACTERIZATION_ENABLED == true) {
        return CHARACTERIZATION_SPEED_DEG_S;
    }

    return controls[servo].speed_deg_s;
}

static void write_position(servo_id_t servo)
{
    uint16_t pulse_us;
    if (joint_deg_to_pulse_us(active_joint(servo), positions_deg[servo], &pulse_us) != JOINT_OK) {
        return;
    }

    if (servo_set_pulse_us(servo, pulse_us) != ESP_OK) {
        return;
    }

    /* Wait forever: every holder only copies a few bytes and never blocks while holding it */
    (void)xSemaphoreTake(states_mutex, portMAX_DELAY);
    states[servo].angle_deg = positions_deg[servo];
    states[servo].pulse_us  = pulse_us;
    (void)xSemaphoreGive(states_mutex);
}

/* Characterization starts at the middle of the full range: the real limits are still unknown */
static float start_position_deg(servo_id_t servo)
{
    if (CHARACTERIZATION_ENABLED == true) {
        return (characterization_joint.min_deg + characterization_joint.max_deg) / 2.0f;
    }

    return controls[servo].start_deg;
}

static void move_to_start(void)
{
    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        /* Clamped so a start angle outside the limits cannot drive a joint into its stop */
        (void)joint_clamp_deg(active_joint(servo_i), start_position_deg(servo_i), &positions_deg[servo_i]);
        write_position(servo_i);
        vTaskDelay(pdMS_TO_TICKS(SERVO_START_STAGGER_MS));
    }
}

static bool read_input(rc_input_t *input)
{
    if ((xEventGroupGetBits(ctx.events) & APP_EVENT_LINK_OK) == 0) {
        return false;
    }

    return (xQueuePeek(ctx.input_queue, input, 0) == pdTRUE);
}

static void disarm_all(void)
{
    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        armed[servo_i] = false;
    }
}

static void update_joint(servo_id_t servo, const rc_input_t *input)
{
    const joint_control_t *control = &controls[servo];

    if (input->switches[control->selector] != control->selector_pos) {
        armed[servo] = false;
        return;
    }

    /* rc_input returns exactly 0 inside the dead zone */
    float axis = input->axes[control->axis];
    if (axis == 0.0f) {
        armed[servo] = true;
        return;
    }

    if (armed[servo] == false) {
        return;
    }

    float target_deg = positions_deg[servo] + (axis * active_speed_deg_s(servo) * CONTROL_PERIOD_S);
    (void)joint_clamp_deg(active_joint(servo), target_deg, &positions_deg[servo]);
    write_position(servo);
}

static void control_task(void *arg)
{
    (void)arg;

    move_to_start();
    ESP_LOGI(TAG, "Joints at start position, characterization %s",
             (CHARACTERIZATION_ENABLED == true) ? "ON" : "OFF");

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

        rc_input_t input;
        if (read_input(&input) == false) {
            disarm_all();
            continue;
        }

        for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
            update_joint(servo_i, &input);
        }
    }
}

esp_err_t control_task_start(QueueHandle_t input_queue, EventGroupHandle_t events)
{
    if (started == true) {
        return ESP_ERR_INVALID_STATE;
    }

    if ((input_queue == NULL) || (events == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    ctx.input_queue = input_queue;
    ctx.events      = events;

    /* Created only once: a failed task creation below keeps it for the next attempt */
    if (states_mutex == NULL) {
        states_mutex = xSemaphoreCreateMutex();
    }

    if (states_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(control_task, "control", CONTROL_TASK_STACK_SIZE, NULL, CONTROL_TASK_PRIORITY, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    started = true;
    return ESP_OK;
}

esp_err_t control_task_get_states(control_joint_state_t states_out[SERVO_COUNT])
{
    if (started == false) {
        return ESP_ERR_INVALID_STATE;
    }

    if (states_out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    (void)xSemaphoreTake(states_mutex, portMAX_DELAY);
    memcpy(states_out, states, sizeof(states));
    (void)xSemaphoreGive(states_mutex);

    return ESP_OK;
}
