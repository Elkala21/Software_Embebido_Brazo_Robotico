#include "control_task.h"
#include "radio_task.h"
#include "rc_input.h"
#include "servo.h"
#include "joint.h"
#include "sequence.h"
#include "sequence_store.h"
#include "switch_gesture.h"
#include "storage_task.h"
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

/* SE released sends the channel minimum and gives manual control; latched, it selects programming */
#define MODE_SWITCH                 RC_SWITCH_SE
#define MANUAL_MODE_POS             RC_SWITCH_POS_LOW

/* 2-position switches report LOW or HIGH; HIGH is the active position */
#define SWITCH_ACTIVE_POS           RC_SWITCH_POS_HIGH

/* Programming gestures: SA is button A (save), SD is button B (delete) */
#define GESTURE_SWITCH_A            RC_SWITCH_SA
#define GESTURE_SWITCH_B            RC_SWITCH_SD
/* 500 ms: a deliberate tap lasts well under half a second */
#define GESTURE_CLICK_MAX_MS        500
/* 400 ms: close to the usual desktop double-click time */
#define GESTURE_DOUBLE_GAP_MS       400
/* 2 s: far longer than a click, so a hold is never triggered by a slow tap */
#define GESTURE_HOLD_MS             2000
/* 5 s: recall overwrites the whole local sequence, so it needs the longest hold */
#define GESTURE_BOTH_HOLD_MS        5000

/* Half deflection: a deliberate flick, well outside the dead zone */
#define STEP_FLICK_THRESHOLD        0.5f

#define SELECTOR_POS_BIT(pos)       ((uint8_t)(1U << (pos)))

/**
 * @brief Enumerate the available control sources
 */
typedef enum {
    CONTROL_SOURCE_AXIS,            /* velocity from one stick axis, gated by a selector switch */
    CONTROL_SOURCE_SWITCH_PAIR,     /* fixed velocity while one of two switches is active */
    CONTROL_SOURCE_KNOB,            /* knob position is the joint position */
} control_source_t;

/**
 * @brief Enumerate the available control modes
 */
typedef struct {
    rc_switch_t     selector;               /* The 3-position switch that enables this control source, selects between SB or SC */
    uint8_t         selector_positions;     /* SELECTOR_POS_BIT of every enabling position for the 3-position switch, selects the enabling position of the selected SB/SC switch. */
    rc_axis_t       axis;                   /* The joystick and axis that provides the velocity input */
} axis_source_t;

/**
 * @brief Structure for switch pair control source
 */
typedef struct {
    rc_switch_t     increase; // The switch that increases the joint position when active
    rc_switch_t     decrease; // The switch that decreases the joint position when active
} switch_pair_source_t;

/**
 * @brief Structure for knob control source
 */
typedef struct {
    rc_knob_t       knob;
} knob_source_t;

/**
 * @brief Structure for joint control
 */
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

/**
 * @brief Structure for the control task context
 */
typedef struct {
    QueueHandle_t       input_queue;
    EventGroupHandle_t  events;
} control_task_ctx_t;

/**
 * @brief Structure for step selection in programming mode, used to select steps within a sequence
 */
typedef struct {
    const char      *name;
    size_t          index;
    bool            flick_armed;
} step_selector_t;

/**
 * @brief Structure for routine control
 */
typedef struct {
    bool            running;
    bool            looping;        /* runs back and forth until stopped */
    sequence_dir_t  direction;      /* of the current run, or of the next one when stopped */
    size_t          last_reached;   /* SEQUENCE_MAX_STEPS: at the end the next run starts from */
    size_t          target;         // The target step index for the current run, or SEQUENCE_MAX_STEPS if no target is set
} routine_t;

// _Static_assert allows compile-time checks, which is useful for ensuring that the number of joints in the sequence matches the number of servos.
_Static_assert(SEQUENCE_JOINT_COUNT == SERVO_COUNT, "a sequence step must hold one angle per servo");

/** @brief Array of control configurations for each joint used during operation*/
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
        .source      = CONTROL_SOURCE_KNOB,
        .knob        = { .knob = RC_KNOB_S1 },
        .speed_deg_s = JOINT_SPEED_DEG_S,
        .start_deg   = 180.0f,
        .joint       = JOINT_WRIST_PITCH_LIMITS,
    },
    [SERVO_GRIPPER] = {
        .source      = CONTROL_SOURCE_SWITCH_PAIR,
        .switch_pair = { .increase = RC_SWITCH_SA, .decrease = RC_SWITCH_SD },
        .speed_deg_s = JOINT_SPEED_DEG_S,
        .start_deg   = 90.0f,
        .joint       = JOINT_GRIPPER_LIMITS,
    },
};

/* The whole servo pulse range, the same for every joint, used while on characterization */
static const joint_config_t characterization_joint = JOINT_LIMITS(0, SERVO_SCALE_MAX_DEG);

static const char *TAG = "control";


static bool started = false;                // Flag indicating whether the control task has been started
static control_task_ctx_t ctx;              // The context for the control task, including input queue and event group
static float positions_deg[SERVO_COUNT];    // Current positions of each joint in degrees
static bool armed[SERVO_COUNT];             // Flags indicating whether each servo is armed

/** @brief Configuration for switch gestures */
static const switch_gesture_config_t gesture_config = {
    .click_max_ms  = GESTURE_CLICK_MAX_MS,                         
    .double_gap_ms = GESTURE_DOUBLE_GAP_MS,                         
    .hold_ms       = GESTURE_HOLD_MS,                            
    .both_hold_ms  = GESTURE_BOTH_HOLD_MS,                          
};

static sequence_t local_sequence;       // Local sequence stored in RAM
static sequence_t nvs_sequence;         // Sequence stored in NVS (non-volatile storage)

static step_selector_t local_selector = { .name = "local" };    // Selector for the local sequence, used to select steps within the local sequence
static step_selector_t nvs_selector   = { .name = "NVS" };      // Selector for the NVS sequence, used to select steps within the NVS sequence
static switch_gesture_t gestures;                               // Switch gesture detector for programming gestures (save, delete, recall)

/* Gestures start only after SA and SD were seen released, so a button held while entering is ignored */
static bool gestures_ready = false;


static routine_t routine;                       // Routine for the control task
static bool programming = false;                // Flag indicating whether the system is in programming mode

/* Advanced by one period per cycle, which is relatively exact because the loop runs on xTaskDelayUntil */
static uint32_t uptime_ms = 0;

/* Copy of what was written to the servos and of the mode, shared with other tasks under states_mutex */
static control_joint_state_t states[SERVO_COUNT];
static control_status_t status;
static SemaphoreHandle_t states_mutex = NULL;

/**
 * @brief Get the active joint configuration for a given servo
 * @param servo The servo ID
 * @return Pointer to the active joint configuration
 */
static const joint_config_t *active_joint(servo_id_t servo)
{
    // If characterization is enabled, return the characterization joint configuration; otherwise, return the joint configuration for the specified servo.
    if (CHARACTERIZATION_ENABLED == true) {
        return &characterization_joint;
    }

    return &controls[servo].joint;
}

/**
 * @brief Get the active speed for a given servo
 * @param servo The servo ID
 * @return The active speed in degrees per second
 */
static float active_speed_deg_s(servo_id_t servo)
{
    if (CHARACTERIZATION_ENABLED == true) {
        return CHARACTERIZATION_SPEED_DEG_S;
    }

    return controls[servo].speed_deg_s;
}

/**
 * @brief Write the position of a servo
 * @param servo The servo ID
 */
static void write_position(servo_id_t servo)
{
    uint16_t pulse_us;

    // Convert the position in degrees to a pulse width in microseconds using the active joint configuration. If the conversion fails, return early.
    if (joint_deg_to_pulse_us(active_joint(servo), positions_deg[servo], &pulse_us) != JOINT_OK) {
        return;
    }

    // Set the pulse width for the specified servo. If setting the pulse width fails, return early.
    if (servo_set_pulse_us(servo, pulse_us) != ESP_OK) {
        return;
    }

    /* Wait until the mutex is available, then update the shared state for the servo */
    (void)xSemaphoreTake(states_mutex, portMAX_DELAY);
    states[servo].angle_deg = positions_deg[servo];
    states[servo].pulse_us  = pulse_us;
    (void)xSemaphoreGive(states_mutex);
}

/**
 * @brief Get the starting position for a given servo
 * @param servo The servo ID
 * @return The starting position in degrees
 */
static float start_position_deg(servo_id_t servo)
{
    if (CHARACTERIZATION_ENABLED == true) {
        return (characterization_joint.min_deg + characterization_joint.max_deg) / 2.0f;
    }

    return controls[servo].start_deg;
}

/**
 * @brief Move all joints to their starting positions
 */
static void move_to_start(void)
{
    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        /* Clamped so a start angle outside the limits cannot drive a joint into its stop */
        (void)joint_clamp_deg(active_joint(servo_i), start_position_deg(servo_i), &positions_deg[servo_i]);
        write_position(servo_i);
        vTaskDelay(pdMS_TO_TICKS(SERVO_START_STAGGER_MS));
    }
}

/**
 * @brief Read the latest RC input
 * @param input Pointer to the RC input structure
 * @return true if input is available, false otherwise
 */
static bool read_input(rc_input_t *input)
{
    if ((xEventGroupGetBits(ctx.events) & RADIO_TASK_EVENT_LINK_OK) == 0) {
        return false;
    }

    return (xQueuePeek(ctx.input_queue, input, 0) == pdTRUE);
}

/**
 * @brief Disarm all servos to prevent movement, used when the system is not in manual mode or when a joint is not selected for control
 */
static void disarm_all(void)
{
    // Disarm all servos by setting their armed flags to false
    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        armed[servo_i] = false;
    }
}

/**
 * @brief Check if the system is in manual mode
 * @param input The RC input structure
 * @return true if in manual mode, false otherwise
 */
static bool is_manual_mode(const rc_input_t *input)
{
    return (input->switches[MODE_SWITCH] == MANUAL_MODE_POS);
}

/** 
 * @brief Move a joint by a specified amount 
 * @param servo The ID of the servo to move
 * @param delta_deg The amount in degrees to move the joint
*/
static void move_joint_by(servo_id_t servo, float delta_deg)
{
    float target_deg = positions_deg[servo] + delta_deg;
    (void)joint_clamp_deg(active_joint(servo), target_deg, &positions_deg[servo]);
    write_position(servo);
}

/** 
 * @brief Calculate the rate based on a switch pair
 * @param source The switch pair source
 * @param input The RC input
 * @return The calculated rate
 */
static float switch_pair_rate(const switch_pair_source_t *source, const rc_input_t *input)
{
    float rate = 0.0f;

    // If the increase switch is in the active position, increment the rate by 1.0f
    if (input->switches[source->increase] == SWITCH_ACTIVE_POS) {
        rate += 1.0f;
    }

    // If the decrease switch is in the active position, decrement the rate by 1.0f
    if (input->switches[source->decrease] == SWITCH_ACTIVE_POS) {
        rate -= 1.0f;
    }

    return rate;
}

/** 
 * @brief Calculate the velocity rate for a joint
 * @param control The joint control configuration
 * @param input The RC input
 * @param rate The calculated rate
 * @return true if the joint is selected, false otherwise
 */
static bool velocity_rate(const joint_control_t *control, const rc_input_t *input, float *rate)
{
    // If the control source is a switch pair, calculate the rate based on the switch pair and return true.
    if (control->source == CONTROL_SOURCE_SWITCH_PAIR) {
        *rate = switch_pair_rate(&control->switch_pair, input);
        return true;
    }

    uint8_t position_bit = SELECTOR_POS_BIT(input->switches[control->axis.selector]);
    // If the joint is not selected (the selector switch is not in the enabling position), return false.
    if ((control->axis.selector_positions & position_bit) == 0U) {
        return false;
    }

    // If the joint is selected, get the rate from the specified axis and return true.
    *rate = input->axes[control->axis.axis];
    return true;
}

/**
 * @brief Update the position of a joint based on its velocity control
 * @param servo The ID of the servo to update
 * @param input The RC input
 */
static void update_velocity_joint(servo_id_t servo, const rc_input_t *input)
{
    float rate;

    // Calculate the velocity rate for the specified joint. If the joint is not selected, disarm it and return early.
    if (velocity_rate(&controls[servo], input, &rate) == false) {
        armed[servo] = false;
        return;
    }

    /* rc_input returns exactly 0 inside the dead zone */
    if (rate == 0.0f) {
        armed[servo] = true;
        return;
    }

    // If the joint is not armed, return early to prevent movement.
    if (armed[servo] == false) {
        return;
    }

    move_joint_by(servo, rate * active_speed_deg_s(servo) * CONTROL_PERIOD_S);
}

/** 
 * @brief Update the position of a joint based on its knob control
 * @param servo The ID of the servo to update
 * @param input The RC input
 */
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

/** 
 * @brief Update the position of a joint based on its control source 
 * @param servo The ID of the servo to update
 * @param input The RC input
 * */
static void update_joint(servo_id_t servo, const rc_input_t *input)
{
    if (controls[servo].source == CONTROL_SOURCE_KNOB) {
        update_knob_joint(servo, input);
        return;
    }

    update_velocity_joint(servo, input);
}

/**
 * @brief Log the current step selection
 * @param selector The step selector
 * @param sequence The sequence containing the steps
 */
static void log_step(const step_selector_t *selector, const sequence_t *sequence)
{
    const char *content = "empty";

    if (sequence->steps[selector->index].used == true) {
        content = "used";
    }

    ESP_LOGI(TAG, "%s[%u] selected (%s)", selector->name, (unsigned int)selector->index, content);
}

/**
 * @brief Select a step based on the axis input
 * @param selector The step selector
 * @param axis The axis input value
 * @param sequence The sequence containing the steps
 */
static void select_step(step_selector_t *selector, float axis, const sequence_t *sequence)
{
    // If the axis is centered (0.0f), arm the flick mechanism and return early.
    if (axis == 0.0f) {
        selector->flick_armed = true;
        return;
    }

    // If the flick mechanism is not armed or the axis deflection is below the threshold, return early without changing the selection.
    if ((selector->flick_armed == false) || (fabsf(axis) < STEP_FLICK_THRESHOLD)) {
        return;
    }

    selector->flick_armed = false;
    // If the axis is positive and the current index is less than the maximum, increment the index to select the next step.
    if ((axis > 0.0f) && (selector->index < (SEQUENCE_MAX_STEPS - 1U))) {
        selector->index++;
    }

    // If the axis is negative and the current index is greater than zero, decrement the index to select the previous step.
    if ((axis < 0.0f) && (selector->index > 0U)) {
        selector->index--;
    }

    // Log the newly selected step after changing the index.
    log_step(selector, sequence);
}

/** @brief Request to save the NVS sequence */
static void request_nvs_save(void)
{
    esp_err_t err = storage_task_request_save(&nvs_sequence);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS save request failed: %s", esp_err_to_name(err));
    }
}

/** @brief Save a step to the local sequence */
static void save_local_step(void)
{
    if (sequence_set_step(&local_sequence, local_selector.index, positions_deg) != SEQUENCE_OK) {
        ESP_LOGW(TAG, "local[%u] not saved", (unsigned int)local_selector.index);
        return;
    }

    ESP_LOGI(TAG, "Arm pose saved in local[%u]", (unsigned int)local_selector.index);
}

/** @brief Delete a step from the local sequence */
static void delete_local_step(void)
{
    (void)sequence_clear_step(&local_sequence, local_selector.index);
    ESP_LOGI(TAG, "local[%u] deleted", (unsigned int)local_selector.index);
}

/** @brief Save a step to the NVS sequence */
static void save_nvs_step(void)
{
    (void)sequence_copy_step(&nvs_sequence, &local_sequence, nvs_selector.index);
    request_nvs_save();
    ESP_LOGI(TAG, "local[%u] copied to NVS[%u]", (unsigned int)nvs_selector.index, (unsigned int)nvs_selector.index);
}

/** @brief Delete a step from the NVS sequence */
static void delete_nvs_step(void)
{
    (void)sequence_clear_step(&nvs_sequence, nvs_selector.index);   // Clear the step in the NVS sequence at the specified index
    request_nvs_save();                                             // Request to save the updated NVS sequence to non-volatile storage
    ESP_LOGI(TAG, "NVS[%u] deleted", (unsigned int)nvs_selector.index);
}

/** @brief Reset the routine */
static void reset_routine(void)
{
    routine.running      = false;
    routine.looping      = false;
    routine.direction    = SEQUENCE_DIR_FORWARD;
    routine.last_reached = SEQUENCE_MAX_STEPS;
}

/** @brief Recall the NVS sequence into the local sequence */
static void recall_nvs(void)
{
    local_sequence = nvs_sequence;
    reset_routine();
    ESP_LOGI(TAG, "NVS sequence recalled into local");
}

/** @brief End the current routine run */
static void end_run(void)
{
    routine.running      = false;
    routine.last_reached = SEQUENCE_MAX_STEPS;

    if (routine.direction == SEQUENCE_DIR_FORWARD) {
        routine.direction = SEQUENCE_DIR_BACKWARD;
        return;
    }

    routine.direction = SEQUENCE_DIR_FORWARD;
}

/** @brief Begin a routine run */
static bool begin_run(void)
{
    size_t first;

    //  If the last reached step is SEQUENCE_MAX_STEPS, it means that no step has been reached yet, 
    //  so we need to find the first used step in the sequence based on the current direction. 
    //  If the last reached step is not SEQUENCE_MAX_STEPS, we can start from the last reached 
    //  step and find the next used step in the sequence based on the current direction.
    if (sequence_find_used(&local_sequence, routine.last_reached, routine.direction, &first) != SEQUENCE_OK) {
        return false;
    }

    routine.target  = first;
    routine.running = true;
    return true;
}

/**
 * @brief Start a routine run
 * @param looping If true, the routine will run back and forth until stopped
 */
static void start_routine(bool looping)
{
    if (begin_run() == false) {
        ESP_LOGW(TAG, "No local step to run");
        end_run();
        return;
    }

    routine.looping = looping;
    ESP_LOGI(TAG, "Routine started %s%s", (routine.direction == SEQUENCE_DIR_FORWARD) ? "forward" : "backward",
             (looping == true) ? " in a loop" : "");
}

/**
 * @brief Stop the routine
 * @param reason The reason for stopping the routine
 */
static void stop_routine(const char *reason)
{
    if (routine.running == false) {
        return;
    }

    routine.running = false;
    routine.looping = false;
    ESP_LOGW(TAG, "Routine stopped: %s", reason);
}

/**
 * @brief Move the joints towards the target positions
 * @param target_deg The target positions for each joint
 * @return true if the target is reached, false otherwise
 */
static bool move_towards(const float target_deg[SERVO_COUNT])
{
    float clamped_deg[SERVO_COUNT];
    float time_s = 0.0f;

    // Calculate the clamped target positions and the time required to reach them for each servo
    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        clamped_deg[servo_i] = positions_deg[servo_i];
        (void)joint_clamp_deg(active_joint(servo_i), target_deg[servo_i], &clamped_deg[servo_i]);
        time_s = fmaxf(time_s, fabsf(clamped_deg[servo_i] - positions_deg[servo_i]) / active_speed_deg_s(servo_i));
    }

    // Calculate the fraction of the distance to move based on the control period
    float fraction = 1.0f;

    if (time_s > CONTROL_PERIOD_S) {
        fraction = CONTROL_PERIOD_S / time_s;
    }

    // Move each joint towards its clamped target position by the calculated fraction of the distance
    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        move_joint_by(servo_i, (clamped_deg[servo_i] - positions_deg[servo_i]) * fraction);
    }

    return (fraction == 1.0f);
}

/** @brief Update the running routine */
static void update_routine(void)
{
    float target_deg[SEQUENCE_JOINT_COUNT];

    // If the routine is not running, there is nothing to update, so we return early.
    if (sequence_get_step(&local_sequence, routine.target, target_deg) != SEQUENCE_OK) {
        end_run();
        return;
    }

    // Move the joints towards the target positions. If the target is not reached, 
    // we return early to continue moving in the next update.
    if (move_towards(target_deg) == false) {
        return;
    }

    routine.last_reached = routine.target;

    // If the next used step in the sequence is found, we return early to continue moving towards it in the next update.
    if (sequence_find_used(&local_sequence, routine.target, routine.direction, &routine.target) == SEQUENCE_OK) {
        return;
    }

    end_run();

    // If the routine is not set to loop, we log that the routine has finished and return early.
    if (routine.looping == false) {
        ESP_LOGI(TAG, "Routine finished");
        return;
    }

    /* A loop turns around at each end without logging, so it does not flood the monitor */
    if (begin_run() == true) {
        return;
    }

    routine.looping = false;
    ESP_LOGW(TAG, "Routine loop ended: no local step to run");
}

/**
 * @brief Handle the both gesture
 * @param kind The kind of gesture event
 */
static void handle_both_gesture(switch_gesture_event_kind_t kind)
{
    if (kind == SWITCH_GESTURE_EVENT_CLICK) {
        start_routine(false);
        return;
    }

    if (kind == SWITCH_GESTURE_EVENT_DOUBLE_CLICK) {
        start_routine(true);
        return;
    }

    if (kind == SWITCH_GESTURE_EVENT_HOLD) {
        recall_nvs();
    }
}

/**
 * @brief Handle the save gesture
 * @param kind The kind of gesture event
 */
static void handle_save_gesture(switch_gesture_event_kind_t kind)
{
    if (kind == SWITCH_GESTURE_EVENT_DOUBLE_CLICK) {
        save_local_step();
        return;
    }

    if (kind == SWITCH_GESTURE_EVENT_HOLD) {
        save_nvs_step();
    }
}

/**
 * @brief Handle the delete gesture
 * @param kind The kind of gesture event
 */
static void handle_delete_gesture(switch_gesture_event_kind_t kind)
{
    if (kind == SWITCH_GESTURE_EVENT_DOUBLE_CLICK) {
        delete_local_step();
        return;
    }

    if (kind == SWITCH_GESTURE_EVENT_HOLD) {
        delete_nvs_step();
    }
}

/**
 * @brief Handle a gesture event
 * @param event The gesture event
 */
static void handle_gesture(const switch_gesture_event_t *event)
{
    if (event->buttons == SWITCH_GESTURE_BOTH) {
        handle_both_gesture(event->kind);
        return;
    }

    if (event->buttons == SWITCH_GESTURE_A) {
        handle_save_gesture(event->kind);
        return;
    }

    if (event->buttons == SWITCH_GESTURE_B) {
        handle_delete_gesture(event->kind);
    }
}

/**
 * @brief Read the gesture state from the input
 * @param input The RC input
 * @param event The gesture event to populate
 */
static void read_gesture(const rc_input_t *input, switch_gesture_event_t *event)
{
    bool a_pressed = (input->switches[GESTURE_SWITCH_A] == SWITCH_ACTIVE_POS);
    bool b_pressed = (input->switches[GESTURE_SWITCH_B] == SWITCH_ACTIVE_POS);

    event->kind    = SWITCH_GESTURE_EVENT_NONE;
    event->buttons = SWITCH_GESTURE_NONE;

    if (gestures_ready == false) {
        gestures_ready = (a_pressed == false) && (b_pressed == false);
        return;
    }

    (void)switch_gesture_update(&gestures, a_pressed, b_pressed, uptime_ms, event);
}

/**
 * @brief Update the gesture handling
 * @param input The RC input
 */
static void update_gestures(const rc_input_t *input)
{
    switch_gesture_event_t event;
    read_gesture(input, &event);
    handle_gesture(&event);
}

/**
 * @brief Check if a loop stop is requested
 * @param input The RC input
 * @return true if a loop stop is requested, false otherwise
 */
static bool loop_stop_requested(const rc_input_t *input)
{
    if (is_manual_mode(input) == true) {
        return true;
    }

    switch_gesture_event_t event;
    read_gesture(input, &event);
    return (event.kind == SWITCH_GESTURE_EVENT_DOUBLE_CLICK) && (event.buttons == SWITCH_GESTURE_BOTH);
}

/**
 * @brief Update the running routine based on the input
 * @param input The RC input
 */
static void update_running_routine(const rc_input_t *input)
{
    if (routine.looping == false) {
        update_routine();
        return;
    }

    if (loop_stop_requested(input) == true) {
        stop_routine("loop stopped");
        return;
    }

    update_routine();
}

/**
 * @brief Enter the programming mode
 */
static void enter_programming(void)
{
    programming = true;
    (void)switch_gesture_init(&gestures, &gesture_config);
    gestures_ready = false;
    local_selector.flick_armed = false;
    nvs_selector.flick_armed   = false;
    ESP_LOGI(TAG, "Programming mode");
    log_step(&local_selector, &local_sequence);
    log_step(&nvs_selector, &nvs_sequence);
}

/**
 * @brief Update the programming mode
 * @param input The RC input
 */
static void update_programming(const rc_input_t *input)
{
    disarm_all();

    if (programming == false) {
        enter_programming();
    }

    select_step(&local_selector, input->axes[RC_AXIS_LEFT_X], &local_sequence);
    select_step(&nvs_selector, input->axes[RC_AXIS_RIGHT_X], &nvs_sequence);
    update_gestures(input);
}

/**
 * @brief Update the manual control mode
 * @param input The RC input
 */
static void update_manual(const rc_input_t *input)
{
    if (programming == true) {
        programming = false;
        ESP_LOGI(TAG, "Manual mode");
    }

    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        update_joint(servo_i, input);
    }
}

/**
 * @brief Publish the current control status
 * @param mode The control mode
 */
static void publish_status(control_mode_t mode)
{
    control_status_t current = {
        .mode            = mode,
        .local_index     = local_selector.index,
        .local_used      = local_sequence.steps[local_selector.index].used,
        .nvs_index       = nvs_selector.index,
        .nvs_used        = nvs_sequence.steps[nvs_selector.index].used,
        .routine_forward = (routine.direction == SEQUENCE_DIR_FORWARD),
        .routine_looping = routine.looping,
    };

    (void)xSemaphoreTake(states_mutex, portMAX_DELAY);
    status = current;
    (void)xSemaphoreGive(states_mutex);
}

/**
 * @brief Load the sequences from storage
 */
static void load_sequences(void)
{
    (void)sequence_clear(&local_sequence);
    reset_routine();

    esp_err_t err = sequence_store_load(&nvs_sequence);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS sequence not loaded: %s", esp_err_to_name(err));
    }
}

/**
 * @brief   Main control task function.
 * @details This function runs in a loop, reading RC input, 
 *          updating joint positions, handling programming gestures, 
 *          and managing routines.
 * @param arg The task argument. Unused in this implementation.
 */
static void control_task(void *arg)
{
    (void)arg;

    load_sequences();
    move_to_start();
    ESP_LOGI(TAG, "Joints at start position, characterization %s",
             (CHARACTERIZATION_ENABLED == true) ? "ON" : "OFF");

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        (void)xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
        uptime_ms += CONTROL_PERIOD_MS; // Advance uptime by the control, helps us track time for gestures and other time-based events
        
        rc_input_t input;
        // Read the latest RC input; if the radio link is lost, disarm all servos, stop any running routine, exit programming mode, and publish the no-link status
        if (read_input(&input) == false) {
            disarm_all();
            stop_routine("radio link lost");
            programming = false;
            publish_status(CONTROL_MODE_NO_LINK);
            continue;
        }

        // If a routine is running, disarm all servos, update the routine based on the input, and publish the routine mode status
        if (routine.running == true) {
            disarm_all();
            update_running_routine(&input);
            publish_status(CONTROL_MODE_ROUTINE);
            continue;
        }

        // If the system is in manual mode, update the manual control based on the input and publish the manual mode status
        if (is_manual_mode(&input) == true) {
            update_manual(&input);
            publish_status(CONTROL_MODE_MANUAL);
            continue;
        }

        // If the system is not in manual mode, update the programming mode based on the input and publish the programming mode status
        update_programming(&input);
        publish_status(CONTROL_MODE_PROGRAMMING);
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

esp_err_t control_task_get_status(control_status_t *status_out)
{
    if (started == false) {
        return ESP_ERR_INVALID_STATE;
    }

    if (status_out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    (void)xSemaphoreTake(states_mutex, portMAX_DELAY);
    *status_out = status;
    (void)xSemaphoreGive(states_mutex);

    return ESP_OK;
}
