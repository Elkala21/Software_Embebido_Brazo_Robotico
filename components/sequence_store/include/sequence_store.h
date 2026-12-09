#ifndef SEQUENCE_STORE_H
#define SEQUENCE_STORE_H

#include "sequence.h"
#include "esp_err.h"

/*
 * Both functions require the NVS flash to be initialized (nvs_flash_init).
 * They write flash, so a call can block for tens of milliseconds.
 */

/* A missing or incompatible stored sequence loads as an empty sequence and returns ESP_OK */
esp_err_t sequence_store_load(sequence_t *sequence);

/* Replaces the stored sequence; nothing changes on error */
esp_err_t sequence_store_save(const sequence_t *sequence);

#endif /* SEQUENCE_STORE_H */
