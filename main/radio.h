#pragma once

#include <stdbool.h>

#include "esp_codec_dev.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "lvgl.h"

void radio_create(lv_obj_t* screen);
void radio_start(esp_codec_dev_handle_t device, SemaphoreHandle_t audio_lock);
void radio_show(bool visible);
void radio_set_connected(bool connected);
