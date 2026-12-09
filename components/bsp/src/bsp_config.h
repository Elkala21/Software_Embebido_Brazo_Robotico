#ifndef BSP_CONFIG_H
#define BSP_CONFIG_H

#include "driver/gpio.h"
#include "driver/i2c_types.h"
#include "driver/ledc.h"
#include "driver/uart.h"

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

/*
 * UART2: UART0 is taken by the USB console and UART1 defaults to the flash
 * pins. GPIO16 is the UART2 RX pin in the ESP32 pin map.
 */
#define BSP_RECEIVER_UART_NUM                   UART_NUM_2
#define BSP_RECEIVER_RX_GPIO                    GPIO_NUM_16
/* 420000: CRSF baud rate, the ExpressLRS receiver default */
#define BSP_RECEIVER_BAUD_RATE                  420000
/* 256: the driver requires an RX buffer larger than the 128-byte hardware FIFO */
#define BSP_RECEIVER_RX_BUFFER_SIZE             256

/*
 * GPIO21/22: the default I2C pins of the ESP32 DevKit, which I2C modules and
 * their examples expect. Neither is a strapping pin.
 */
#define BSP_DISPLAY_I2C_PORT                    I2C_NUM_0
#define BSP_DISPLAY_SDA_GPIO                    GPIO_NUM_21
#define BSP_DISPLAY_SCL_GPIO                    GPIO_NUM_22
/* 0x3C: 7-bit address of SSD1306 modules with the address pin (SA0) tied low, the usual wiring */
#define BSP_DISPLAY_I2C_ADDRESS                 0x3C
/* 400 kHz: I2C fast mode, the maximum the SSD1306 supports; a full frame takes ~25 ms */
#define BSP_DISPLAY_I2C_FREQ_HZ                 400000
/* 50 ms: twice the longest transfer, so only a hung bus times out */
#define BSP_DISPLAY_I2C_TIMEOUT_MS              50
/* 7: filters glitches shorter than 7 APB clock cycles, the value used by the ESP-IDF examples */
#define BSP_DISPLAY_I2C_GLITCH_FILTER           7

#endif /* BSP_CONFIG_H */
