#ifndef SEQUENCE_H
#define SEQUENCE_H

#include <stdbool.h>
#include <stddef.h>

/* Must match the number of servos of the arm; the user of the component checks it */
#define SEQUENCE_JOINT_COUNT    6
#define SEQUENCE_MAX_STEPS      10

/** @brief Error codes for the sequence component */
typedef enum {
    SEQUENCE_OK,
    SEQUENCE_ERR_INVALID_ARG,
    SEQUENCE_ERR_EMPTY,
} sequence_err_t;

/** @brief Direction for searching through the sequence */
typedef enum {
    SEQUENCE_DIR_FORWARD,
    SEQUENCE_DIR_BACKWARD,
} sequence_dir_t;

/** @brief Represents a single step in the sequence */
typedef struct {
    bool    used;
    float   angles_deg[SEQUENCE_JOINT_COUNT];
} sequence_step_t;

/** @brief Represents the entire sequence */
typedef struct {
    sequence_step_t steps[SEQUENCE_MAX_STEPS];
} sequence_t;

/** 
 * @brief Clear the entire sequence
 * @param sequence The sequence to clear
 * @return SEQUENCE_OK if successful, otherwise an error code
 */
sequence_err_t sequence_clear(sequence_t *sequence);

/**
 * @brief Set a step in the sequence
 * @param sequence The sequence to modify
 * @param index The index of the step to set
 * @param angles_deg The angles in degrees for each joint
 * @return SEQUENCE_OK if successful, otherwise an error code
 */
sequence_err_t sequence_set_step(sequence_t *sequence, size_t index, const float angles_deg[SEQUENCE_JOINT_COUNT]);

/**
 * @brief Clear a step in the sequence
 * @param sequence The sequence to modify
 * @param index The index of the step to clear
 * @return SEQUENCE_OK if successful, otherwise an error code
 */
sequence_err_t sequence_clear_step(sequence_t *sequence, size_t index);

/**
 * @brief Get a step from the sequence
 * @param sequence The sequence to read from
 * @param index The index of the step to get
 * @param angles_deg The array to store the angles in degrees for each joint
 * @return SEQUENCE_OK if successful, otherwise an error code
 */
sequence_err_t sequence_get_step(const sequence_t *sequence, size_t index, float angles_deg[SEQUENCE_JOINT_COUNT]);

/**
 * @brief Copy a step from one sequence to another
 * @param destination The sequence to copy to
 * @param source The sequence to copy from
 * @param index The index of the step to copy
 * @return SEQUENCE_OK if successful, otherwise an error code
 */
sequence_err_t sequence_copy_step(sequence_t *destination, const sequence_t *source, size_t index);

/**
 * @brief Find the first used step in the sequence
 * @param sequence The sequence to search
 * @param from The index to start searching from
 * @param direction The direction to search
 * @param found The index of the found step
 * @return SEQUENCE_OK if successful, otherwise an error code
 */
sequence_err_t sequence_find_used(const sequence_t *sequence, size_t from, sequence_dir_t direction, size_t *found);

#endif /* SEQUENCE_H */
