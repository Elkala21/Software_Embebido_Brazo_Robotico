#ifndef DISPLAY_H
#define DISPLAY_H

#include "esp_err.h"

/* Text lines that fit the 128x64 SSD1306 with the 6x10 pixel font */
#define DISPLAY_LINE_COUNT      6
#define DISPLAY_LINE_CHARS      21

/*
 * Creates the I2C bus and initializes the panel. A missing or unconnected
 * panel does not make it fail: the error shows up on the first write.
 */
esp_err_t display_init(void);

/** 
 * @brief Replaces the whole screen with the given lines; a NULL line is left blank
 * and longer lines are cut at the screen edge. Blocks for the I2C transfer
 * (about 25 ms). Not thread-safe: call it from a single task.
 * @param lines An array of strings representing the lines to display
 * @return The error code of the operation
 */
esp_err_t display_write_lines(const char *const lines[DISPLAY_LINE_COUNT]);

#endif /* DISPLAY_H */
