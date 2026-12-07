#ifndef CRSF_H
#define CRSF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Protocol limit: address + length byte + up to 62 bytes of type, payload and CRC */
#define CRSF_FRAME_MAX_SIZE     64
#define CRSF_CHANNEL_COUNT      16

typedef enum {
    CRSF_OK,
    CRSF_ERR_INVALID_ARG,
    CRSF_ERR_BAD_CRC,
} crsf_err_t;

/* Raw 11-bit values: 172 = -100 %, 992 = center, 1811 = +100 % */
typedef struct {
    uint16_t values[CRSF_CHANNEL_COUNT];
} crsf_channels_t;

/* Owned by the caller; fields are private to crsf.c */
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
