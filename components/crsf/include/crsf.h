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

crsf_err_t crsf_parser_init(crsf_parser_t *parser);

/*
 * Feeds one received byte. When it completes a valid RC channels frame, writes
 * the 16 channels to *channels and sets *ready to true; otherwise *channels is
 * left untouched. Returns CRSF_ERR_BAD_CRC when a complete frame was discarded.
 */
crsf_err_t crsf_parser_feed(crsf_parser_t *parser, uint8_t byte, crsf_channels_t *channels, bool *ready);

#endif /* CRSF_H */
