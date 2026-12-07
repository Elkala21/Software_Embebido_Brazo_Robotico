#ifndef APP_EVENTS_H
#define APP_EVENTS_H

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

/* Bits of the application event group shared by all tasks */
#define APP_EVENT_LINK_OK   ((EventBits_t)1U << 0)

#endif /* APP_EVENTS_H */
