#pragma once

#include <stdbool.h>
#include "lvgl.h"

typedef enum {
    WEATHER_CURRENT,
    WEATHER_FORECAST,
    WEATHER_SATELLITE,
    WEATHER_HIDDEN,
} weather_view_t;

void weather_create(lv_obj_t* screen);
void weather_show(weather_view_t view);
void weather_start(void);
void weather_set_connected(bool connected);
void weather_set_wifi_error(int reason);
