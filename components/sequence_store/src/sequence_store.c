#include "sequence_store.h"
#include "sequence.h"
#include "esp_err.h"
#include "nvs.h"
#include <stdbool.h>
#include <stddef.h>

/* NVS namespaces and keys are limited to 15 characters */
#define SEQUENCE_STORE_NAMESPACE    "arm"
#define SEQUENCE_STORE_KEY          "sequence"

/** 
 * @brief Copy valid steps from a stored sequence to a sequence
 * @param stored The stored sequence
 * @param sequence The sequence to copy to
 */
static void copy_valid_steps(const sequence_t *stored, sequence_t *sequence)
{
    for (size_t step_i = 0; step_i < SEQUENCE_MAX_STEPS; step_i++) {
        if (stored->steps[step_i].used != true) {
            continue;
        }

        (void)sequence_set_step(sequence, step_i, stored->steps[step_i].angles_deg);
    }
}

/** 
 * @brief Read a blob from NVS
 * @param handle The NVS handle
 * @param stored The sequence to read into
 * @return ESP_OK if successful, or an error code otherwise
 */
static esp_err_t read_blob(nvs_handle_t handle, sequence_t *stored)
{
    size_t length = 0;
    esp_err_t err = nvs_get_blob(handle, SEQUENCE_STORE_KEY, NULL, &length);
    if (err != ESP_OK) return err;

    if (length != sizeof(*stored)) {
        return ESP_ERR_INVALID_SIZE;
    }

    return nvs_get_blob(handle, SEQUENCE_STORE_KEY, stored, &length);
}

esp_err_t sequence_store_load(sequence_t *sequence)
{
    if (sequence == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    (void)sequence_clear(sequence);

    nvs_handle_t handle;
    esp_err_t err = nvs_open(SEQUENCE_STORE_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }

    if (err != ESP_OK) {
        return err;
    }

    sequence_t stored;
    err = read_blob(handle, &stored);
    nvs_close(handle);

    if ((err == ESP_ERR_NVS_NOT_FOUND) || (err == ESP_ERR_INVALID_SIZE)) {
        return ESP_OK;
    }

    if (err != ESP_OK) {
        return err;
    }

    copy_valid_steps(&stored, sequence);
    return ESP_OK;
}

esp_err_t sequence_store_save(const sequence_t *sequence)
{
    if (sequence == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(SEQUENCE_STORE_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;

    err = nvs_set_blob(handle, SEQUENCE_STORE_KEY, sequence, sizeof(*sequence));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    nvs_close(handle);
    return err;
}
