#include "bsp.h"
#include "servo.h"
#include "receiver.h"
#include "display.h"
#include "esp_err.h"

esp_err_t bsp_init(void)
{
    esp_err_t err;

    err = servo_init();
    if (err != ESP_OK) return err;

    err = receiver_init();
    if (err != ESP_OK) return err;

    err = display_init();
    if (err != ESP_OK) return err;

    return ESP_OK;
}
