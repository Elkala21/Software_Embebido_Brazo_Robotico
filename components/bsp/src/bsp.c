#include "bsp.h"
#include "servo.h"
#include "receiver.h"
#include "display.h"
#include "esp_err.h"

/**
 * @details This file contains the implementation of the board support package (BSP) 
 *          initialization function. It initializes the servo, receiver, and display 
 *          components of the system. Each component's initialization function is called 
 *          in sequence, and if any of them fails, the error code is returned immediately. 
 *          If all components are initialized successfully, ESP_OK is returned.
 */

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
