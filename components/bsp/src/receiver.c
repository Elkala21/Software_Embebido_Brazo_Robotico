#include "receiver.h"
#include "bsp_config.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** 
 * @details This file contains the implementation of the receiver component 
 *          of the board support package (BSP).
 * 
 *          It initializes the UART for receiving data from the radio receiver and provides
 *          functions to read the received data. The receiver is configured to use a specific
 *          baud rate, data bits, parity, stop bits, and flow control settings as defined in 
 *          the BSP configuration.
 * 
 */

/// Flag indicating whether the receiver has been initialized
static bool initialized = false; 

/** @brief Configures the UART for receiver operation */
static esp_err_t uart_configuration(void)
{
    uart_config_t cfg = {
        .baud_rate  = BSP_RECEIVER_BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,             //We receive 8 bits of data from the receiver, although channels are 11 bits, the receiver packs them into 8-bit bytes
        .parity     = UART_PARITY_DISABLE,          // Disable parity, CRSF has a 8-bit payload and a CRC, so no parity is needed
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE, 
        .source_clk = UART_SCLK_DEFAULT, //
    };

    esp_err_t err = uart_param_config(BSP_RECEIVER_UART_NUM, &cfg);
    if (err != ESP_OK) return err;

    //RX input in our devkit is connected to TX pin of the receiver, so we only need to configure the RX pin, the rest are not used
    err = uart_set_pin(BSP_RECEIVER_UART_NUM, UART_PIN_NO_CHANGE, BSP_RECEIVER_RX_GPIO,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);                             
    if (err != ESP_OK) return err;

    return uart_driver_install(BSP_RECEIVER_UART_NUM, BSP_RECEIVER_RX_BUFFER_SIZE, 0, 0, NULL, 0);
}

/**
 * @brief Read all bytes currently buffered in the UART driver
 * @param buffer The buffer to store the received bytes
 * @param size The size of the buffer
 * @param received The number of bytes actually read
 */
static esp_err_t read_buffered(uint8_t *buffer, size_t size, size_t *received)
{
    size_t buffered = 0;
    esp_err_t err = uart_get_buffered_data_len(BSP_RECEIVER_UART_NUM, &buffered);
    if (err != ESP_OK) return err;

    if (buffered > size) {
        buffered = size;
    }

    int count = uart_read_bytes(BSP_RECEIVER_UART_NUM, buffer, buffered, 0);
    if (count < 0) {
        return ESP_FAIL;
    }

    *received = (size_t)count;
    return ESP_OK;
}

esp_err_t receiver_init(void)
{
    if (initialized == true) {
        return ESP_OK;
    }

    esp_err_t err = uart_configuration();
    if (err != ESP_OK) return err;

    initialized = true;
    return ESP_OK;
}

esp_err_t receiver_read(uint8_t *buffer, size_t size, size_t *received, uint32_t timeout_ms)
{
    if (initialized == false) {
        return ESP_ERR_INVALID_STATE;
    }

    if ((buffer == NULL) || (received == NULL) || (size == 0)) {
        return ESP_ERR_INVALID_ARG;
    }

    *received = 0;

    // Wait for the first byte, then read the rest of the bytes already in the driver buffer without waiting
    int count = uart_read_bytes(BSP_RECEIVER_UART_NUM, buffer, 1, pdMS_TO_TICKS(timeout_ms));
    if (count < 0) {
        return ESP_FAIL;
    }

    if (count == 0) {
        return ESP_ERR_TIMEOUT;
    }

    size_t rest_of_bytes = 0;
    esp_err_t err = read_buffered(&buffer[1], size - 1, &rest_of_bytes);
    if (err != ESP_OK) return err;

    // The first byte was read successfully, so we have at least one byte
    *received = 1 + rest_of_bytes;
    return ESP_OK;
}
