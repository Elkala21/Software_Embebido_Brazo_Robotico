#ifndef BSP_CONFIG_H
#define BSP_CONFIG_H

#include "driver/gpio.h"
#include "driver/ledc.h"

/*
 * Servo signals grouped on one DevKit header: output-capable pins with no
 * strapping or flash function, so servo wiring cannot affect boot.
 */
#define BSP_SERVO_BASE_GPIO                     GPIO_NUM_13
#define BSP_SERVO_SHOULDER_GPIO                 GPIO_NUM_14
#define BSP_SERVO_ELBOW_GPIO                    GPIO_NUM_27
#define BSP_SERVO_WRIST_PITCH_GPIO              GPIO_NUM_32
#define BSP_SERVO_WRIST_ROLL_GPIO               GPIO_NUM_33
#define BSP_SERVO_GRIPPER_GPIO                  GPIO_NUM_25

#define BSP_SERVO_BASE_LEDC_CHANNEL             LEDC_CHANNEL_0
#define BSP_SERVO_SHOULDER_LEDC_CHANNEL         LEDC_CHANNEL_1
#define BSP_SERVO_ELBOW_LEDC_CHANNEL            LEDC_CHANNEL_2
#define BSP_SERVO_WRIST_PITCH_LEDC_CHANNEL      LEDC_CHANNEL_3
#define BSP_SERVO_WRIST_ROLL_LEDC_CHANNEL       LEDC_CHANNEL_4
#define BSP_SERVO_GRIPPER_LEDC_CHANNEL          LEDC_CHANNEL_5

/* Low speed mode: the only LEDC mode available on every ESP32 variant */
#define BSP_SERVO_LEDC_SPEED_MODE               LEDC_LOW_SPEED_MODE
/* One timer shared by the six channels: every servo uses the same 50 Hz frame */
#define BSP_SERVO_LEDC_TIMER                    LEDC_TIMER_0
/* 50 Hz (20 ms frame): standard refresh rate for analog servos like the MG995 */
#define BSP_SERVO_LEDC_FREQ_HZ                  50
#define BSP_SERVO_PERIOD_US                     (1000000U / BSP_SERVO_LEDC_FREQ_HZ)
/*
 * 14 bits: 20 ms / 16384 = 1.22 us per step, well below the MG995 dead band
 * (~5 us), so every pulse change the servo can feel is representable.
 */
#define BSP_SERVO_LEDC_RESOLUTION               LEDC_TIMER_14_BIT
#define BSP_SERVO_LEDC_TICKS_PER_PERIOD         (1U << BSP_SERVO_LEDC_RESOLUTION)

#endif /* BSP_CONFIG_H */
