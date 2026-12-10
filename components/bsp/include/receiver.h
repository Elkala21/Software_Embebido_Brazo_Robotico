#ifndef RECEIVER_H
#define RECEIVER_H

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

/* Configures the receiver pin with 8-bit UART. Safe to call more than once: returns ESP_OK if already initialized */
esp_err_t receiver_init(void);

/*
 * Blocks up to timeout_ms for the first byte, then returns it together with
 * every byte already waiting, up to size. *received holds the byte count.
 * Returns ESP_ERR_TIMEOUT if nothing arrived within timeout_ms.
 */
esp_err_t receiver_read(uint8_t *buffer, size_t size, size_t *received, uint32_t timeout_ms);

#endif /* RECEIVER_H */
