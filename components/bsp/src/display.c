#include "display.h"
#include "bsp_config.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "u8g2.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/**
 * @details This file contains the implementation of the display component 
 *          of the board support package (BSP).
 * 
 *          It initializes the I2C bus and the u8g2 library for controlling the display.
 *          The display is configured to use the 6x10 font, which allows for 21 columns and 
 *          6 rows of text on a 128x64 pixel display.
 */

/* u8g2 sends at most 32 bytes per transfer: data goes in 24-byte chunks plus a control byte */
#define DISPLAY_TRANSFER_MAX_SIZE   32
/* 6x10 font: 21 columns and 6 rows of text on 128x64 pixels */
#define DISPLAY_FONT                u8g2_font_6x10_tf
#define DISPLAY_LINE_HEIGHT_PX      10
/* u8g2 places text by its baseline; 8 px leaves room for the font ascent above it */
#define DISPLAY_FIRST_BASELINE_PX   8

static bool initialized = false;
static i2c_master_bus_handle_t bus = NULL;
static i2c_master_dev_handle_t device = NULL;
static u8g2_t u8g2;

/* Bytes of the transfer u8g2 is building, sent as one I2C write when it ends */
static uint8_t transfer[DISPLAY_TRANSFER_MAX_SIZE];
static size_t transfer_length = 0;
/* First error of the current frame; u8g2 callbacks cannot return an esp_err_t */
static esp_err_t frame_err = ESP_OK;

/** 
 * @brief Records the first error of the current frame
 * @param err The error to record
 */
static void record_error(esp_err_t err)
{
    if (frame_err == ESP_OK) {
        frame_err = err;
    }
}

/** 
 * @brief Appends bytes to the transfer buffer
 * @param data The data to append
 * @param length The number of bytes to append
 * @return 1 if successful, 0 otherwise
 */
static uint8_t append_bytes(const uint8_t *data, size_t length)
{
    if (length > (sizeof(transfer) - transfer_length)) {
        record_error(ESP_ERR_INVALID_SIZE);
        return 0;
    }

    memcpy(&transfer[transfer_length], data, length);
    transfer_length += length;
    return 1;
}

/** 
 * @brief Sends the current transfer buffer through the I2C master driver
 * @return 1 if successful, 0 otherwise
 */
static uint8_t send_transfer(void)
{
    esp_err_t err = i2c_master_transmit(device, transfer, transfer_length, BSP_DISPLAY_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        record_error(err);
        return 0;
    }

    return 1;
}

/** 
 * @brief u8g2 byte callback for handling I2C transfers
 * @param u8x8 The u8g2 instance
 * @param msg The message to handle
 * @param arg_int The integer argument
 * @param arg_ptr The pointer argument
 * @return 1 if successful, 0 otherwise
 */
static uint8_t byte_callback(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr)
{
    (void)u8x8;

    switch (msg) {
    case U8X8_MSG_BYTE_INIT:
    case U8X8_MSG_BYTE_SET_DC:
        return 1;
    case U8X8_MSG_BYTE_START_TRANSFER:
        transfer_length = 0;
        return 1;
    case U8X8_MSG_BYTE_SEND:
        return append_bytes((const uint8_t *)arg_ptr, arg_int);
    case U8X8_MSG_BYTE_END_TRANSFER:
        return send_transfer();
    default:
        return 0;
    }
}

/** 
 * @brief u8g2 GPIO and delay callback: I2C needs no GPIO control, only the delays
 * @param u8x8 The u8g2 instance
 * @param msg The message to handle
 * @param arg_int The integer argument
 * @param arg_ptr The pointer argument
 * @return 1 if successful, 0 otherwise
 */
static uint8_t gpio_and_delay_callback(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr)
{
    (void)u8x8;
    (void)arg_ptr;

    if (msg == U8X8_MSG_DELAY_MILLI) {
        vTaskDelay(pdMS_TO_TICKS(arg_int));
    }

    return 1;
}

/** @brief Configures the I2C bus for display operation using the ESP-IDF I2C master driver u8g2 */
static esp_err_t bus_configuration(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port                     = BSP_DISPLAY_I2C_PORT,
        .sda_io_num                   = BSP_DISPLAY_SDA_GPIO,
        .scl_io_num                   = BSP_DISPLAY_SCL_GPIO,
        .clk_source                   = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt            = BSP_DISPLAY_I2C_GLITCH_FILTER,
        /* Backup only: SSD1306 modules carry their own pull-up resistors */
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus); //i2c_master.c is essentially a library that implements a higher-level I2C master driver on top of the ESP-IDF I2C driver, which is used by u8g2.
    if (err != ESP_OK) return err;

    i2c_device_config_t device_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = BSP_DISPLAY_I2C_ADDRESS,
        .scl_speed_hz    = BSP_DISPLAY_I2C_FREQ_HZ,
    };

    return i2c_master_bus_add_device(bus, &device_cfg, &device);
}

esp_err_t display_init(void)
{
    if (initialized == true) {
        return ESP_OK;
    }

    esp_err_t err = bus_configuration();
    if (err != ESP_OK) return err;

    /* Full frame buffer (_f): the whole screen is drawn in RAM and sent at once */
    u8g2_Setup_ssd1306_i2c_128x64_noname_f(&u8g2, U8G2_R0, byte_callback, gpio_and_delay_callback);
    u8g2_InitDisplay(&u8g2);
    u8g2_SetPowerSave(&u8g2, 0);
    u8g2_SetFont(&u8g2, DISPLAY_FONT);

    initialized = true;
    return ESP_OK;
}

esp_err_t display_write_lines(const char *const lines[DISPLAY_LINE_COUNT])
{
    if (initialized == false) {
        return ESP_ERR_INVALID_STATE;
    }

    if (lines == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    frame_err = ESP_OK;
    u8g2_ClearBuffer(&u8g2);

    for (size_t line_i = 0; line_i < DISPLAY_LINE_COUNT; line_i++) {
        if (lines[line_i] == NULL) {
            continue;
        }

        /* At most 58 px for the last line, so the narrowing to the u8g2 coordinate type is safe */
        u8g2_uint_t baseline_px = (u8g2_uint_t)(DISPLAY_FIRST_BASELINE_PX + (line_i * DISPLAY_LINE_HEIGHT_PX));
        u8g2_DrawStr(&u8g2, 0, baseline_px, lines[line_i]);
    }

    u8g2_SendBuffer(&u8g2);
    return frame_err;
}
