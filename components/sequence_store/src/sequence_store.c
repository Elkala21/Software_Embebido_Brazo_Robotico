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
    // Iterate through all steps in the stored sequence
    for (size_t step_i = 0; step_i < SEQUENCE_MAX_STEPS; step_i++) {
        if (stored->steps[step_i].used != true) {
            continue;
        }

        // Copy the valid step from the stored sequence to the target sequence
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

/**
 * @brief Load the stored NVS sequence into a local sequence
 * @param sequence The sequence to load into
 * @return ESP_OK if successful, otherwise an error code
 */
esp_err_t sequence_store_load(sequence_t *sequence)
{
    // Check for NULL pointer
    if (sequence == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    (void)sequence_clear(sequence); // Clear the target sequence before loading


    nvs_handle_t handle;
    // Open the NVS namespace for reading; if it doesn't exist, return ESP_OK to indicate an empty sequence
    esp_err_t err = nvs_open(SEQUENCE_STORE_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }

    // If opening the NVS namespace failed for any other reason, return the error
    if (err != ESP_OK) {
        return err;
    }

    sequence_t stored;
    // Read the stored sequence from NVS; if it fails, close the handle and return the error
    err = read_blob(handle, &stored);
    nvs_close(handle);

    if ((err == ESP_ERR_NVS_NOT_FOUND) || (err == ESP_ERR_INVALID_SIZE)) {
        return ESP_OK;
    }

    if (err != ESP_OK) {
        return err;
    }

    // Copy valid steps from the stored NVS sequence to the target local sequence
    copy_valid_steps(&stored, sequence);
    return ESP_OK;
}

esp_err_t sequence_store_save(const sequence_t *sequence)
{
    if (sequence == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    // Open the NVS namespace for writing; if it fails, return the error
    esp_err_t err = nvs_open(SEQUENCE_STORE_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;

    // Save the sequence to NVS as a blob; if it succeeds, commit the changes
    err = nvs_set_blob(handle, SEQUENCE_STORE_KEY, sequence, sizeof(*sequence));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }

    // Close the NVS handle and return the result of the save operation
    nvs_close(handle);
    return err;
}
