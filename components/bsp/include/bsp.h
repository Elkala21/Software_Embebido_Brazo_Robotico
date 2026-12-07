#ifndef BSP_H
#define BSP_H

#include "esp_err.h"

/* Initializes every board peripheral; safe to call more than once */
esp_err_t bsp_init(void);

#endif /* BSP_H */
