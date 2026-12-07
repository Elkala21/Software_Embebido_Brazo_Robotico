#include "bsp.h"
#include "servo.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* 1500 us: nominal center of a hobby servo */
#define SERVO_START_PULSE_US    1500
/* Staggered start: each MG995 draws a current peak (~1-2 A) when it starts moving */
#define SERVO_START_STAGGER_MS  100

void app_main(void)
{
    ESP_ERROR_CHECK(bsp_init());

    for (servo_id_t servo_i = 0; servo_i < SERVO_COUNT; servo_i++) {
        ESP_ERROR_CHECK(servo_set_pulse_us(servo_i, SERVO_START_PULSE_US));
        vTaskDelay(pdMS_TO_TICKS(SERVO_START_STAGGER_MS));
    }
}
