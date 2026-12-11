#ifndef SEQUENCE_STORE_H
#define SEQUENCE_STORE_H

#include "sequence.h"
#include "esp_err.h"

/*
 * Both functions require the NVS flash to be initialized (nvs_flash_init).
 * They write flash, so a call can block for tens of milliseconds.
 */


 /**
  * @brief Load the stored NVS sequence into a local sequence
  * @param sequence The sequence to load into
  * @return ESP_OK if successful, otherwise an error code
  */
esp_err_t sequence_store_load(sequence_t *sequence);

/**
 * @brief Save a local sequence to the stored NVS sequence
 * @param sequence The sequence to save
 * @return ESP_OK if successful, otherwise an error code
 */
esp_err_t sequence_store_save(const sequence_t *sequence);

#endif /* SEQUENCE_STORE_H */
