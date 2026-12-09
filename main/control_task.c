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
#include <math.h>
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

/* Servo scale: 0-180 deg spans the whole SERVO_PULSE_MIN_US-SERVO_PULSE_MAX_US range */
#define SERVO_SCALE_MAX_DEG         180
#define SERVO_SCALE_SPAN_US         (SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US)

/*
 * Pulse of a whole-degree angle on the servo scale, rounded to the nearest us.
 * Integer math so it is a compile-time constant usable in the tables below.
 */
#define SERVO_SCALE_PULSE_US(deg)   ((uint16_t)(SERVO_PULSE_MIN_US +                                \
                                     (((deg) * SERVO_SCALE_SPAN_US) + (SERVO_SCALE_MAX_DEG / 2))     \
                                     / SERVO_SCALE_MAX_DEG))

/* Limits in whole degrees on the servo scale; 0-180 is the full travel and sets no limit */
#define JOINT_LIMITS(min, max)      { .min_deg = (float)(min), .max_deg = (float)(max),     \
                                      .pulse_at_min_us = SERVO_SCALE_PULSE_US(min),         \
                                      .pulse_at_max_us = SERVO_SCALE_PULSE_US(max) }

#define JOINT_BASE_LIMITS           JOINT_LIMITS(0, 110)
#define JOINT_WRIST_ROLL_LIMITS     JOINT_LIMITS(0, 180)
#define JOINT_GRIPPER_LIMITS        JOINT_LIMITS(60, 135)
#define JOINT_SHOULDER_LIMITS       JOINT_LIMITS(30, 75)
#define JOINT_ELBOW_LIMITS          JOINT_LIMITS(45, 180)
#define JOINT_WRIST_PITCH_LIMITS    JOINT_LIMITS(0, 180)

/* Kconfig leaves a disabled bool option undefined */
#ifndef CONFIG_ARM_CHARACTERIZATION
#define CONFIG_ARM_CHARACTERIZATION 0
#endif
#define CHARACTERIZATION_ENABLED    (CONFIG_ARM_CHARACTERIZATION == 1)
/* 20 deg/s: slow enough to stop the joint right as it touches its physical stop */
#define CHARACTERIZATION_SPEED_DEG_S 20.0f

/* SE released sends the channel minimum; any other position locks the whole arm */
#define ARM_LOCK_SWITCH             RC_SWITCH_SE
#define ARM_UNLOCKED_POS            RC_SWITCH_POS_LOW

/* 2-position switches report LOW or HIGH; HIGH is the active position */
#define SWITCH_ACTIVE_POS           RC_SWITCH_POS_HIGH

#define SELECTOR_POS_BIT(pos)       ((uint8_t)(1U << (pos)))

typedef enum {
    CONTROL_SOURCE_AXIS,            /* velocity from one stick axis, gated by a selector switch */
    CONTROL_SOURCE_SWITCH_PAIR,     /* fixed velocity while one of two switches is active */
    CONTROL_SOURCE_KNOB,            /* knob position is the joint position */
} control_source_t;

typedef struct {
    rc_switch_t     selector;
    uint8_t         selector_positions;     /* SELECTOR_POS_BIT of every enabling position */
    rc_axis_t       axis;
} axis_source_t;

typedef struct {
    rc_switch_t     increase;
    rc_switch_t     decrease;
} switch_pair_source_t;

typedef struct {
    rc_knob_t       knob;
} knob_source_t;

typedef struct {
    control_source_t source;
    union {
        axis_source_t           axis;
        switch_pair_source_t    switch_pair;
        knob_source_t           knob;
    };
    float           speed_deg_s;    /* knob joints: maximum speed while following the knob */
    float           start_deg;
    joint_config_t  joint;
} joint_control_t;

typedef struct {
    QueueHandle_t       input_queue;
    EventGroupHandle_t  events;
} control_task_ctx_t;

/* SB drives the left stick, SC the right stick; positions LOW, MID, HIGH = 1st, 2nd, 3rd */
static const joint_control_t controls[SERVO_COUNT] = {
    [SERVO_BASE] = {
        .source      = CONTROL_SOURCE_AXIS,
        .axis        = { .selector = RC_SWITCH_SB, .axis = RC_AXIS_LEFT_X,
                         .selector_positions = SELECTOR_POS_BIT(RC_SWITCH_POS_LOW) |
                                               SELECTOR_POS_BIT(RC_SWITCH_POS_HIGH) },
        .speed_deg_s = JOINT_SPEED_DEG_S,
        .start_deg   = 90.0f,
        .joint       = JOINT_BASE_LIMITS,
    },
    [SERVO_SHOULDER] = {
        .source      = CONTROL_SOURCE_AXIS,
        .axis        = { .selector = RC_SWITCH_SB, .axis = RC_AXIS_LEFT_Y,
                         .selector_positions = SELECTOR_POS_BIT(RC_SWITCH_POS_LOW) |
                                               SELECTOR_POS_BIT(RC_SWITCH_POS_MID) },
        .speed_deg_s = JOINT_SPEED_DEG_S,
        .start_deg   = 30.0f,
        .joint       = JOINT_SHOULDER_LIMITS,
    },
    [SERVO_ELBOW] = {
        .source      = CONTROL_SOURCE_AXIS,
        .axis        = { .selector = RC_SWITCH_SC, .axis = RC_AXIS_RIGHT_Y,
                         .selector_positions = SELECTOR_POS_BIT(RC_SWITCH_POS_LOW) |
                                               SELECTOR_POS_BIT(RC_SWITCH_POS_MID) },
        .speed_deg_s = JOINT_SPEED_DEG_S,
        .start_deg   = 120.0f,
        .joint       = JOINT_ELBOW_LIMITS,
    },
    [SERVO_WRIST_ROLL] = {
        .source      = CONTROL_SOURCE_AXIS,
        .axis        = { .selector = RC_SWITCH_SC, .axis = RC_AXIS_RIGHT_X,
                         .selector_positions = SELECTOR_POS_BIT(RC_SWITCH_POS_LOW) |
                                               SELECTOR_POS_BIT(RC_SWITCH_POS_HIGH) },
        .speed_deg_s = JOINT_SPEED_DEG_S,
        .start_deg   = 0.0f,
        .joint       = JOINT_WRIST_ROLL_LIMITS,
    },
    [SERVO_WRIST_PITCH] = {
        .source      = CONTROL_SOURCE_SWITCH_PAIR,
        .switch_pair = { .increase = RC_SWITCH_SA, .decrease = RC_SWITCH_SD },
        .speed_deg_s = JOINT_SPEED_DEG_S,
        .start_deg   = 180.0f,
        .joint       = JOINT_WRIST_PITCH_LIMITS,
    },
    [SERVO_GRIPPER] = {
        .source      = CONTROL_SOURCE_KNOB,
        .knob        = { .knob = RC_KNOB_S1 },
        .speed_deg_s = JOINT_SPEED_DEG_S,
        .start_deg   = 90.0f,
        .joint       = JOINT_GRIPPER_LIMITS,
    },
};

/* The whole servo pulse range, the same for every joint */
static const joint_config_t characterization_joint = JOINT_LIMITS(0, SERVO_SCALE_MAX_DEG);

static const char *TAG = "control";

static bool started = false;
static control_task_ctx_t ctx;
static float positions_deg[SERVO_COUNT];
/* A velocity joint moves only after its input was seen at rest while selected */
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

static bool is_arm_unlocked(const rc_input_t *input)
{
    return (input->switches[ARM_LOCK_SWITCH] == ARM_UNLOCKED_POS);
}

static void move_joint_by(servo_id_t servo, float delta_deg)
{
    float target_deg = positions_deg[servo] + delta_deg;
    (void)joint_clamp_deg(active_joint(servo), target_deg, &positions_deg[servo]);
    write_position(servo);
}

/* Both switches active cancel out, so the joint holds still */
static float switch_pair_rate(const switch_pair_source_t *source, const rc_input_t *input)
{
    float rate = 0.0f;

    if (input->switches[source->increase] == SWITCH_ACTIVE_POS) {
        rate += 1.0f;
    }

    if (input->switches[source->decrease] == SWITCH_ACTIVE_POS) {
        rate -= 1.0f;
    }

    return rate;
}

/* Writes the commanded rate (-1.0 to 1.0); returns false if the joint is not selected */
static bool velocity_rate(const joint_control_t *control, const rc_input_t *input, float *rate)
{
    if (control->source == CONTROL_SOURCE_SWITCH_PAIR) {
        *rate = switch_pair_rate(&control->switch_pair, input);
        return true;
    }

    uint8_t position_bit = SELECTOR_POS_BIT(input->switches[control->axis.selector]);
    if ((control->axis.selector_positions & position_bit) == 0U) {
        return false;
    }

    *rate = input->axes[control->axis.axis];
    return true;
}

static void update_velocity_joint(servo_id_t servo, const rc_input_t *input)
{
    float rate;
    if (velocity_rate(&controls[servo], input, &rate) == false) {
        armed[servo] = false;
        return;
    }

    /* rc_input returns exactly 0 inside the dead zone */
    if (rate == 0.0f) {
        armed[servo] = true;
        return;
    }

    if (armed[servo] == false) {
        return;
    }

    move_joint_by(servo, rate * active_speed_deg_s(servo) * CONTROL_PERIOD_S);
}

/* Follows the knob at most at the joint speed, so a fast turn cannot make it jump */
static void update_knob_joint(servo_id_t servo, const rc_input_t *input)
{
    const joint_config_t *joint = active_joint(servo);
    float knob = input->knobs[controls[servo].knob.knob];

    float target_deg = joint->min_deg + (((knob + 1.0f) / 2.0f) * (joint->max_deg - joint->min_deg));
    float max_step_deg = active_speed_deg_s(servo) * CONTROL_PERIOD_S;
    float step_deg = fminf(fmaxf(target_deg - positions_deg[servo], -max_step_deg), max_step_deg);

    if (step_deg == 0.0f) {
        return;
    }

    move_joint_by(servo, step_deg);
}

static void update_joint(servo_id_t servo, const rc_input_t *input)
{
    if (controls[servo].source == CONTROL_SOURCE_KNOB) {
        update_knob_joint(servo, input);
        return;
    }

    update_velocity_joint(servo, input);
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

        if (is_arm_unlocked(&input) == false) {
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
