#include "crsf.h"
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Frame layout: [address][length][type][payload ...][crc], length counts type..crc */
#define CRSF_ADDRESS_INDEX                  0
#define CRSF_LENGTH_INDEX                   1
#define CRSF_TYPE_INDEX                     2
#define CRSF_PAYLOAD_INDEX                  3
/* Bytes not counted by the length field: address and length itself */
#define CRSF_FRAME_OVERHEAD                 2

/* Smallest frame body: type + crc */
#define CRSF_LENGTH_MIN                     2
#define CRSF_LENGTH_MAX                     (CRSF_FRAME_MAX_SIZE - CRSF_FRAME_OVERHEAD)

/* Receivers address frames to the flight controller; some use the transmitter address */
#define CRSF_ADDRESS_FLIGHT_CONTROLLER      0xC8
#define CRSF_ADDRESS_TRANSMITTER            0xEE

#define CRSF_FRAMETYPE_RC_CHANNELS          0x16
/* 16 channels x 11 bits = 176 bits = 22 bytes, plus type and crc */
#define CRSF_RC_CHANNELS_LENGTH             24
#define CRSF_CHANNEL_BITS                   11
#define CRSF_CHANNEL_MASK                   ((1U << CRSF_CHANNEL_BITS) - 1U)

/* CRC-8/DVB-S2 (polynomial x^8 + x^7 + x^6 + x^4 + x^2 + 1), as the CRSF spec requires */
#define CRC8_DVB_S2_POLY                    0xD5
#define CRC8_MSB                            0x80

/** 
 * @brief Checks if a byte is a valid CRSF sync byte. 
 * @param byte The byte to check
 * @return true if the byte is a valid sync byte, false otherwise
 */
static bool is_sync_byte(uint8_t byte)
{
    return (byte == CRSF_ADDRESS_FLIGHT_CONTROLLER) || (byte == CRSF_ADDRESS_TRANSMITTER);
}

/** 
 * @brief Checks if length is valid buffer and CRSF sync size.
 * @param length The length to check
 * @return true if the length is valid, false otherwise
 */
static bool is_valid_length(uint8_t length)
{
    return (length >= CRSF_LENGTH_MIN) && (length <= CRSF_LENGTH_MAX);
}

/** 
 * @brief Calculates the total size of a frame based on its length byte and address.
 * @param parser The CRSF parser instance
 * @return The total size of the frame
 */
static size_t frame_size(const crsf_parser_t *parser)
{
    return (size_t)parser->frame[CRSF_LENGTH_INDEX] + CRSF_FRAME_OVERHEAD;
}

/** 
 * @brief Shifts a CRC-8 value and applies the polynomial if necessary.
 * @param crc The CRC-8 value to shift
 * @return The shifted CRC-8 value
 */
static uint8_t crc8_shift(uint8_t crc)
{
    if ((crc & CRC8_MSB) != 0) {
        return (uint8_t)((crc << 1) ^ CRC8_DVB_S2_POLY);
    }

    return (uint8_t)(crc << 1);
}

/**
 * @brief Calculates the CRC-8/DVB-S2 of a data buffer.
 * @param data The data buffer
 * @param length The length of the data buffer
 * @return The calculated CRC-8 value
 */
static uint8_t crc8_dvb_s2(const uint8_t *data, size_t length)
{
    uint8_t crc = 0;

    for (size_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < CHAR_BIT; bit++) {
            crc = crc8_shift(crc);
        }
    }

    return crc;
}

/** 
 * @brief Unpacks the CRSF channel values from a payload buffer.
 * @param payload The payload buffer
 * @param channels The CRSF channels structure to populate
 */
static void unpack_channels(const uint8_t *payload, crsf_channels_t *channels)
{
    uint32_t bits      = 0;
    size_t   bit_count = 0;
    size_t   byte_i    = 0;

    for (size_t ch = 0; ch < CRSF_CHANNEL_COUNT; ch++) {
        while (bit_count < CRSF_CHANNEL_BITS) {
            bits |= (uint32_t)payload[byte_i] << bit_count;
            byte_i++;
            bit_count += CHAR_BIT;
        }

        channels->values[ch] = (uint16_t)(bits & CRSF_CHANNEL_MASK);
        bits >>= CRSF_CHANNEL_BITS;
        bit_count -= CRSF_CHANNEL_BITS;
    }
}

/** 
 * @brief Processes a complete CRSF frame.
 * @param frame The CRSF frame to process
 * @param channels The CRSF channels structure to populate
 * @param ready A pointer to a boolean indicating if the frame is ready
 * @return The error code of the operation
 */
static crsf_err_t process_frame(const uint8_t *frame, crsf_channels_t *channels, bool *ready)
{
    uint8_t length    = frame[CRSF_LENGTH_INDEX];
    size_t  crc_index = (size_t)length + CRSF_FRAME_OVERHEAD - 1U;

    /* The CRC covers type and payload: everything between the length byte and the CRC */
    uint8_t crc = crc8_dvb_s2(&frame[CRSF_TYPE_INDEX], (size_t)length - 1U);

    if (crc != frame[crc_index]) {
        return CRSF_ERR_BAD_CRC;
    }

    /* Other valid frame types (link statistics, telemetry) are not used */
    if ((frame[CRSF_TYPE_INDEX] != CRSF_FRAMETYPE_RC_CHANNELS) || (length != CRSF_RC_CHANNELS_LENGTH)) {
        return CRSF_OK;
    }

    // Unpack the channel values from the payload into the channels structure
    unpack_channels(&frame[CRSF_PAYLOAD_INDEX], channels);
    *ready = true;

    return CRSF_OK;
}

crsf_err_t crsf_parser_init(crsf_parser_t *parser)
{
    if (parser == NULL) {
        return CRSF_ERR_INVALID_ARG;
    }

    parser->length = 0;

    return CRSF_OK;
}

crsf_err_t crsf_parser_feed(crsf_parser_t *parser, uint8_t byte, crsf_channels_t *channels, bool *ready)
{
    if ((parser == NULL) || (channels == NULL) || (ready == NULL)) {
        return CRSF_ERR_INVALID_ARG;
    }

    *ready = false;

    if ((parser->length == CRSF_ADDRESS_INDEX) && (is_sync_byte(byte) == false)) {
        return CRSF_OK;
    }

    parser->frame[parser->length] = byte;
    parser->length++;

    if ((parser->length == (CRSF_LENGTH_INDEX + 1)) && (is_valid_length(byte) == false)) {
        parser->length = 0;
        return CRSF_OK;
    }

    if ((parser->length <= CRSF_LENGTH_INDEX) || (parser->length < frame_size(parser))) {
        return CRSF_OK;
    }

    parser->length = 0;

    // Process the complete frame and check for errors
    return process_frame(parser->frame, channels, ready);
}
