#include "servo.h"
#include "bsp_config.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @details This file contains the implementation of the servo component
 *          of the board support package (BSP).
 * 
 *          It initializes the LEDC timer and channels for controlling the servos.
 *          The servo control is based on PWM signals, where the pulse width determines
 *          the position of the servo. The pulse width is converted to a duty cycle value 
 *          for the LEDC driver.
 */

typedef struct {
    gpio_num_t      gpio;
    ledc_channel_t  ledc_channel;
} servo_channel_t;

static bool initialized = false;

/** @brief Array of servo channel configurations, indexed by servo_id_t */
static const servo_channel_t channels[SERVO_COUNT] = {
    [SERVO_BASE]        = {.gpio = BSP_SERVO_BASE_GPIO,         .ledc_channel = BSP_SERVO_BASE_LEDC_CHANNEL},
    [SERVO_SHOULDER]    = {.gpio = BSP_SERVO_SHOULDER_GPIO,     .ledc_channel = BSP_SERVO_SHOULDER_LEDC_CHANNEL},
    [SERVO_ELBOW]       = {.gpio = BSP_SERVO_ELBOW_GPIO,        .ledc_channel = BSP_SERVO_ELBOW_LEDC_CHANNEL},
    [SERVO_WRIST_PITCH] = {.gpio = BSP_SERVO_WRIST_PITCH_GPIO,  .ledc_channel = BSP_SERVO_WRIST_PITCH_LEDC_CHANNEL},
    [SERVO_WRIST_ROLL]  = {.gpio = BSP_SERVO_WRIST_ROLL_GPIO,   .ledc_channel = BSP_SERVO_WRIST_ROLL_LEDC_CHANNEL},
    [SERVO_GRIPPER]     = {.gpio = BSP_SERVO_GRIPPER_GPIO,      .ledc_channel = BSP_SERVO_GRIPPER_LEDC_CHANNEL},
};

/** 
 * @brief Configures the LEDC timer for servo control
 * @return ESP_OK on success, or an error code on failure
 */
static esp_err_t timer_configuration(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode         = BSP_SERVO_LEDC_SPEED_MODE,
        .duty_resolution    = BSP_SERVO_LEDC_RESOLUTION,
        .timer_num          = BSP_SERVO_LEDC_TIMER,
        .freq_hz            = BSP_SERVO_LEDC_FREQ_HZ,
        .clk_cfg            = LEDC_AUTO_CLK,
    };

    return ledc_timer_config(&timer_cfg);
}

/**
 * @brief Configures a LEDC channel for servo control 
 * @param servo_i The servo identifier 
 * @return ESP_OK on success, or an error code on failure
 */
static esp_err_t channel_configuration(servo_id_t servo_i)
{
    ledc_channel_config_t channel_cfg = {
        .gpio_num   = channels[servo_i].gpio,
        .speed_mode = BSP_SERVO_LEDC_SPEED_MODE,
        .channel    = channels[servo_i].ledc_channel,
        .timer_sel  = BSP_SERVO_LEDC_TIMER,
        .duty       = 0,    /* no pulses: the servo holds still until the first command */
        .hpoint     = 0,
        .intr_type  = LEDC_INTR_DISABLE,
    };

    return ledc_channel_config(&channel_cfg);
}

/** 
 * @brief Converts a pulse width in microseconds to a duty cycle value
 * @param pulse_us The pulse width in microseconds
 * @return The duty cycle value
 */
static uint32_t pulse_to_duty(uint16_t pulse_us)
{
    return (((uint32_t)pulse_us * BSP_SERVO_LEDC_TICKS_PER_PERIOD) + (BSP_SERVO_PERIOD_US / 2U))
           / BSP_SERVO_PERIOD_US;
}

esp_err_t servo_init(void)
{
    if (initialized == true) {
        return ESP_OK;
    }

    esp_err_t err = timer_configuration();
    if (err != ESP_OK) return err;

    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        err = channel_configuration(servo_i);
        if (err != ESP_OK) return err;
    }

    initialized = true;

    return ESP_OK;
}

esp_err_t servo_set_pulse_us(servo_id_t servo, uint16_t pulse_us)
{
    if (initialized == false) {
        return ESP_ERR_INVALID_STATE;
    }

    if ((servo >= SERVO_COUNT) || (pulse_us < SERVO_PULSE_MIN_US) || (pulse_us > SERVO_PULSE_MAX_US)) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = ledc_set_duty(BSP_SERVO_LEDC_SPEED_MODE, channels[servo].ledc_channel, pulse_to_duty(pulse_us));
    if (err != ESP_OK) return err;

    return ledc_update_duty(BSP_SERVO_LEDC_SPEED_MODE, channels[servo].ledc_channel);
}
