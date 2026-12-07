#include "control_task.h"
#include "app_events.h"
#include "rc_input.h"
#include "servo.h"
#include "joint.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include <stdbool.h>
#include <stdint.h>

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
 * Placeholder until each joint is characterized: on a 0-180 deg = 500-2500 us
 * scale, 45-135 deg is 1000-2000 us, the MG995 nominal range.
 */
#define JOINT_PLACEHOLDER_LIMITS    { .min_deg = 45.0f, .max_deg = 135.0f,          \
                                      .pulse_at_min_us = 1000, .pulse_at_max_us = 2000 }

typedef struct {
    rc_switch_t     selector;
    rc_switch_pos_t selector_pos;
    rc_axis_t       axis;
    float           speed_deg_s;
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
    [SERVO_BASE]        = { RC_SWITCH_SB, RC_SWITCH_POS_LOW,  RC_AXIS_LEFT_X,  JOINT_SPEED_DEG_S, JOINT_PLACEHOLDER_LIMITS },
    [SERVO_WRIST_ROLL]  = { RC_SWITCH_SB, RC_SWITCH_POS_MID,  RC_AXIS_LEFT_X,  JOINT_SPEED_DEG_S, JOINT_PLACEHOLDER_LIMITS },
    [SERVO_GRIPPER]     = { RC_SWITCH_SB, RC_SWITCH_POS_HIGH, RC_AXIS_LEFT_Y,  JOINT_SPEED_DEG_S, JOINT_PLACEHOLDER_LIMITS },
    [SERVO_SHOULDER]    = { RC_SWITCH_SC, RC_SWITCH_POS_LOW,  RC_AXIS_RIGHT_Y, JOINT_SPEED_DEG_S, JOINT_PLACEHOLDER_LIMITS },
    [SERVO_ELBOW]       = { RC_SWITCH_SC, RC_SWITCH_POS_MID,  RC_AXIS_RIGHT_Y, JOINT_SPEED_DEG_S, JOINT_PLACEHOLDER_LIMITS },
    [SERVO_WRIST_PITCH] = { RC_SWITCH_SC, RC_SWITCH_POS_HIGH, RC_AXIS_RIGHT_Y, JOINT_SPEED_DEG_S, JOINT_PLACEHOLDER_LIMITS },
};

static bool started = false;
static control_task_ctx_t ctx;
static float positions_deg[SERVO_COUNT];
/* A joint moves only after its axis was seen at rest while selected */
static bool armed[SERVO_COUNT];

static void write_position(servo_id_t servo)
{
    uint16_t pulse_us;
    if (joint_deg_to_pulse_us(&controls[servo].joint, positions_deg[servo], &pulse_us) != JOINT_OK) {
        return;
    }

    (void)servo_set_pulse_us(servo, pulse_us);
}

static void move_to_start(void)
{
    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        const joint_config_t *joint = &controls[servo_i].joint;
        positions_deg[servo_i] = (joint->min_deg + joint->max_deg) / 2.0f;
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

    float target_deg = positions_deg[servo] + (axis * control->speed_deg_s * CONTROL_PERIOD_S);
    (void)joint_clamp_deg(&control->joint, target_deg, &positions_deg[servo]);
    write_position(servo);
}

static void control_task(void *arg)
{
    (void)arg;

    move_to_start();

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

    if (xTaskCreate(control_task, "control", CONTROL_TASK_STACK_SIZE, NULL, CONTROL_TASK_PRIORITY, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    started = true;
    return ESP_OK;
}
