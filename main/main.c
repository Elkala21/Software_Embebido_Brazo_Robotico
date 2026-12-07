#include "bsp.h"
#include "servo.h"
#include "receiver.h"
#include "crsf.h"
#include "rc_input.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 1500 us: nominal center of a hobby servo */
#define SERVO_START_PULSE_US        1500
/* Staggered start: each MG995 draws a current peak (~1-2 A) when it starts moving */
#define SERVO_START_STAGGER_MS      100

/* 64: the largest CRSF frame, so one read can hold a whole frame */
#define RECEIVER_BUFFER_SIZE        64
/* 100 ms: several CRSF frame periods; no data for this long means no link */
#define RECEIVER_READ_TIMEOUT_MS    100
#define RECEIVER_REPORT_PERIOD_MS   1000

typedef struct {
    size_t good_frames;
    size_t bad_frames;
} link_stats_t;

static const char switch_pos_letters[] = {
    [RC_SWITCH_POS_LOW]  = 'L',
    [RC_SWITCH_POS_MID]  = 'M',
    [RC_SWITCH_POS_HIGH] = 'H',
};

static void print_link_report(const link_stats_t *stats, const crsf_channels_t *channels)
{
    printf("frames/s %3u ok %3u bad | ", (unsigned)stats->good_frames, (unsigned)stats->bad_frames);

    rc_input_t input;
    if ((stats->good_frames == 0) || (rc_input_decode(channels, &input) != ESP_OK)) {
        printf("no valid frames\n");
        return;
    }

    printf("L(%+.2f, %+.2f) R(%+.2f, %+.2f) | SA %c SB %c SC %c SD %c\n",
           input.axes[RC_AXIS_LEFT_X],  input.axes[RC_AXIS_LEFT_Y],
           input.axes[RC_AXIS_RIGHT_X], input.axes[RC_AXIS_RIGHT_Y],
           switch_pos_letters[input.switches[RC_SWITCH_SA]],
           switch_pos_letters[input.switches[RC_SWITCH_SB]],
           switch_pos_letters[input.switches[RC_SWITCH_SC]],
           switch_pos_letters[input.switches[RC_SWITCH_SD]]);
}

void app_main(void)
{
    ESP_ERROR_CHECK(bsp_init());

    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        ESP_ERROR_CHECK(servo_set_pulse_us(servo_i, SERVO_START_PULSE_US));
        vTaskDelay(pdMS_TO_TICKS(SERVO_START_STAGGER_MS));
    }

    crsf_parser_t parser;
    (void)crsf_parser_init(&parser);

    uint8_t buffer[RECEIVER_BUFFER_SIZE];
    crsf_channels_t channels = {0};
    link_stats_t stats = {0};
    TickType_t last_report = xTaskGetTickCount();

    while (1) {
        size_t received;
        esp_err_t err = receiver_read(buffer, sizeof(buffer), &received, RECEIVER_READ_TIMEOUT_MS);

        if (err == ESP_ERR_TIMEOUT) {
            printf("No data from receiver\n");
            continue;
        }

        if (err != ESP_OK) {
            printf("Error: receiver read failed (%s)\n", esp_err_to_name(err));
            continue;
        }

        for (size_t i = 0; i < received; i++) {
            bool ready;
            crsf_err_t result = crsf_parser_feed(&parser, buffer[i], &channels, &ready);

            stats.bad_frames  += (result == CRSF_ERR_BAD_CRC);
            stats.good_frames += (ready == true);
        }

        TickType_t now = xTaskGetTickCount();
        if ((now - last_report) < pdMS_TO_TICKS(RECEIVER_REPORT_PERIOD_MS)) {
            continue;
        }

        print_link_report(&stats, &channels);
        stats = (link_stats_t){0};
        last_report = now;
    }
}
