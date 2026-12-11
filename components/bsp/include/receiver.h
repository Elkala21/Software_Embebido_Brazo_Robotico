#ifndef RECEIVER_H
#define RECEIVER_H

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

/* Configures the receiver pin with 8-bit UART. Safe to call more than once: returns ESP_OK if already initialized */
esp_err_t receiver_init(void);

/**
 * @brief Read bytes from the receiver UART
 * @param buffer The buffer to store the received bytes.
 * @param size The size of the buffer.
 * @param received The number of bytes actually read.
 * @param timeout_ms The maximum time to wait for the first byte, in milliseconds.
 * @return ESP_OK on success, or an error code on failure.
 */
esp_err_t receiver_read(uint8_t *buffer, size_t size, size_t *received, uint32_t timeout_ms);

#endif /* RECEIVER_H */
