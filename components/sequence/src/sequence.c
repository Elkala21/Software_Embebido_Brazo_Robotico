#include "sequence.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/**
 * @brief Check if the angles in degrees are valid (not NaN)
 * @param angles_deg The array of angles in degrees to check
 * @return true if all angles are valid, false otherwise
 */
static bool angles_are_valid(const float angles_deg[SEQUENCE_JOINT_COUNT])
{
    for (size_t joint_i = 0; joint_i < SEQUENCE_JOINT_COUNT; joint_i++) {
        if (isnan(angles_deg[joint_i]) != 0) {
            return false;
        }
    }

    return true;
}

/**
 * @brief Find the first used step in the sequence in the forward direction
 * @param sequence The sequence to search
 * @param from The index to start searching from
 * @param found The index of the found step
 * @return SEQUENCE_OK if successful, otherwise an error code
 */
static sequence_err_t find_forward(const sequence_t *sequence, size_t from, size_t *found)
{
    size_t start = 0;

    if (from < SEQUENCE_MAX_STEPS) {
        start = from + 1U;
    }

    for (size_t step_i = start; step_i < SEQUENCE_MAX_STEPS; step_i++) {
        if (sequence->steps[step_i].used == true) {
            *found = step_i;
            return SEQUENCE_OK;
        }
    }

    return SEQUENCE_ERR_EMPTY;
}

/**
 * @brief Find the first used step in the sequence in the backward direction
 * @param sequence The sequence to search
 * @param from The index to start searching from
 * @param found The index of the found step
 * @return SEQUENCE_OK if successful, otherwise an error code
 */
static sequence_err_t find_backward(const sequence_t *sequence, size_t from, size_t *found)
{
    for (size_t step_i = from; step_i > 0U; step_i--) {
        if (sequence->steps[step_i - 1U].used == true) {
            *found = step_i - 1U;
            return SEQUENCE_OK;
        }
    }

    return SEQUENCE_ERR_EMPTY;
}

sequence_err_t sequence_clear(sequence_t *sequence)
{
    if (sequence == NULL) {
        return SEQUENCE_ERR_INVALID_ARG;
    }
    // Clear the entire sequence by setting all bytes to zero
    memset(sequence, 0, sizeof(*sequence));
    return SEQUENCE_OK;
}

sequence_err_t sequence_set_step(sequence_t *sequence, size_t index, const float angles_deg[SEQUENCE_JOINT_COUNT])
{
    if ((sequence == NULL) || (angles_deg == NULL) || (index >= SEQUENCE_MAX_STEPS)) {
        return SEQUENCE_ERR_INVALID_ARG;
    }

    if (angles_are_valid(angles_deg) == false) {
        return SEQUENCE_ERR_INVALID_ARG;
    }

    // Copy the angles into the specified step and mark it as used
    memcpy(sequence->steps[index].angles_deg, angles_deg, sizeof(sequence->steps[index].angles_deg));
    sequence->steps[index].used = true;
    return SEQUENCE_OK;
}

sequence_err_t sequence_clear_step(sequence_t *sequence, size_t index)
{
    if ((sequence == NULL) || (index >= SEQUENCE_MAX_STEPS)) {
        return SEQUENCE_ERR_INVALID_ARG;
    }

    // Clear the specified step by setting all bytes to zero
    memset(&sequence->steps[index], 0, sizeof(sequence->steps[index]));
    return SEQUENCE_OK;
}

sequence_err_t sequence_get_step(const sequence_t *sequence, size_t index, float angles_deg[SEQUENCE_JOINT_COUNT])
{
    if ((sequence == NULL) || (angles_deg == NULL) || (index >= SEQUENCE_MAX_STEPS)) {
        return SEQUENCE_ERR_INVALID_ARG;
    }

    if (sequence->steps[index].used == false) {
        return SEQUENCE_ERR_EMPTY;
    }

    // Copy the angles from the specified step into the provided array
    memcpy(angles_deg, sequence->steps[index].angles_deg, sizeof(sequence->steps[index].angles_deg));
    return SEQUENCE_OK;
}

sequence_err_t sequence_copy_step(sequence_t *destination, const sequence_t *source, size_t index)
{
    if ((destination == NULL) || (source == NULL) || (index >= SEQUENCE_MAX_STEPS)) {
        return SEQUENCE_ERR_INVALID_ARG;
    }

    // Copy the step from the source sequence to the destination sequence at the specified index
    destination->steps[index] = source->steps[index];
    return SEQUENCE_OK;
}

sequence_err_t sequence_find_used(const sequence_t *sequence, size_t from, sequence_dir_t direction, size_t *found)
{
    if ((sequence == NULL) || (found == NULL) || (from > SEQUENCE_MAX_STEPS)) {
        return SEQUENCE_ERR_INVALID_ARG;
    }

    if (direction == SEQUENCE_DIR_FORWARD) {
        // Search for the first used step in the forward direction
        return find_forward(sequence, from, found);
    }

    if (direction == SEQUENCE_DIR_BACKWARD) {
        // Search for the first used step in the backward direction
        return find_backward(sequence, from, found);
    }

    return SEQUENCE_ERR_INVALID_ARG;
}
