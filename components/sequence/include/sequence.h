#ifndef SEQUENCE_H
#define SEQUENCE_H

#include <stdbool.h>
#include <stddef.h>

/* Must match the number of servos of the arm; the user of the component checks it */
#define SEQUENCE_JOINT_COUNT    6
#define SEQUENCE_MAX_STEPS      10

typedef enum {
    SEQUENCE_OK,
    SEQUENCE_ERR_INVALID_ARG,
    SEQUENCE_ERR_EMPTY,
} sequence_err_t;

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

sequence_err_t sequence_clear(sequence_t *sequence);

/* Rejects NaN angles */
sequence_err_t sequence_set_step(sequence_t *sequence, size_t index, const float angles_deg[SEQUENCE_JOINT_COUNT]);

sequence_err_t sequence_clear_step(sequence_t *sequence, size_t index);

/* Returns SEQUENCE_ERR_EMPTY if the step is not used */
sequence_err_t sequence_get_step(const sequence_t *sequence, size_t index, float angles_deg[SEQUENCE_JOINT_COUNT]);

/* Copying an empty step empties the destination step */
sequence_err_t sequence_copy_step(sequence_t *destination, const sequence_t *source, size_t index);

/*
 * Finds the first used step after 'from' in the given direction; from equal to
 * SEQUENCE_MAX_STEPS starts the search at the matching end of the sequence.
 * Returns SEQUENCE_ERR_EMPTY if there is none.
 */
sequence_err_t sequence_find_used(const sequence_t *sequence, size_t from, sequence_dir_t direction, size_t *found);

#endif /* SEQUENCE_H */
