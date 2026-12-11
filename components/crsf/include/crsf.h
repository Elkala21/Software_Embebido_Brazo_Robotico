#ifndef CRSF_H
#define CRSF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Protocol limit: address + length byte + up to 62 bytes of type, payload and CRC */
#define CRSF_FRAME_MAX_SIZE     64
#define CRSF_CHANNEL_COUNT      16

/* Channel values at -100 %, center and +100 % of the stick or switch travel */
#define CRSF_CHANNEL_MIN        172
#define CRSF_CHANNEL_MID        992
#define CRSF_CHANNEL_MAX        1811

/** @brief Error codes for CRSF operations. */
typedef enum {
    CRSF_OK,
    CRSF_ERR_INVALID_ARG,
    CRSF_ERR_BAD_CRC,
} crsf_err_t;

/** @brief Represents the decoded state of the CRSF channels. */
typedef struct {
    uint16_t values[CRSF_CHANNEL_COUNT];
} crsf_channels_t;

/** @brief Represents the parser state for decoding CRSF frames. */
typedef struct {
    uint8_t frame[CRSF_FRAME_MAX_SIZE];
    size_t  length;
} crsf_parser_t;

/** 
 * @brief Initializes the CRSF parser.
 * @param parser The CRSF parser instance
 * @return The error code of the operation
 */
crsf_err_t crsf_parser_init(crsf_parser_t *parser);

/**
 * @brief Feeds one received byte to the parser.
 * @param parser The CRSF parser instance
 * @param byte The byte to feed
 * @param channels The CRSF channels structure to populate
 * @param ready A pointer to a boolean indicating if the frame is ready
 * @return The error code of the operation
 */
crsf_err_t crsf_parser_feed(crsf_parser_t *parser, uint8_t byte, crsf_channels_t *channels, bool *ready);

#endif /* CRSF_H */
