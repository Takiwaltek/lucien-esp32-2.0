#include "weather.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "esp_netif_sntp.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "miniz.h"
#include "src/misc/cache/instance/lv_image_cache.h"

#define TAG "weather"
#define WIFI_ONLINE BIT0
#define SATELLITE_VISIBLE BIT1
#define SATELLITE_REQUEST BIT2
#define WEATHER_VISIBLE BIT3
#define FORECAST_DAYS 7
#define SAT_WIDTH 320
#define SAT_HEIGHT 190
#define SAT_FRAMES 8
#define SAT_MAX_BYTES (128 * 1024)

typedef struct {
    uint8_t* data;
    size_t size;
    size_t capacity;
    size_t limit;
    bool failed;
} response_t;

typedef struct {
    char date[11];
    int code;
    double min;
    double max;
    double rain;
} forecast_t;

static EventGroupHandle_t events;
static lv_obj_t* pages[3];
static lv_obj_t* weather_status;
static lv_obj_t* weather_now;
static lv_obj_t* weather_details;
static lv_obj_t* forecast_labels[FORECAST_DAYS];
static lv_obj_t* forecast_accents[FORECAST_DAYS];
static lv_obj_t* satellite_status;
static lv_obj_t* satellite_image;
static lv_obj_t* clock_label;
static uint8_t* sat_frames[SAT_FRAMES];
static lv_image_dsc_t sat_images[SAT_FRAMES];
static time_t sat_times[SAT_FRAMES];
static unsigned int sat_count;
static unsigned int sat_index;
static unsigned int sat_hold;
static bool sat_infrared;

static lv_obj_t* make_label(lv_obj_t* parent, int x, int y, const char* text, uint32_t color) {
    lv_obj_t* label = lv_label_create(parent);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    lv_obj_align(label, LV_ALIGN_TOP_LEFT, x, y);
    lv_label_set_text(label, text);
    return label;
}

static lv_obj_t* add_panel(lv_obj_t* parent, int x, int y, int width, int height, uint32_t color) {
    lv_obj_t* panel = lv_obj_create(parent);
    lv_obj_remove_style_all(panel);
    lv_obj_set_pos(panel, x, y);
    lv_obj_set_size(panel, width, height);
    lv_obj_set_style_bg_color(panel, lv_color_hex(color), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(panel, 6, 0);
    lv_obj_remove_flag(panel, LV_OBJ_FLAG_CLICKABLE);
    return panel;
}

static void satellite_animation(lv_timer_t* timer) {
    (void)timer;
    if (sat_count == 0 || lv_obj_has_flag(pages[WEATHER_SATELLITE], LV_OBJ_FLAG_HIDDEN)) {
        return;
    }
    if (sat_index == sat_count - 1 && sat_hold++ < 4) {
        return;
    }
    sat_hold = 0;
    sat_index = (sat_index + 1) % sat_count;
    struct tm tm;
    localtime_r(&sat_times[sat_index], &tm);
    char text[64];
    snprintf(text, sizeof(text), "Meteosat %s %02d:%02d (%u/%u)", sat_infrared ? "IR108" : "RGB",
             tm.tm_hour, tm.tm_min, sat_index + 1, sat_count);
    lv_image_set_src(satellite_image, &sat_images[sat_index]);
    lv_label_set_text(satellite_status, text);
}

void weather_create(lv_obj_t* screen) {
    events = xEventGroupCreate();
    configASSERT(events != NULL);
    for (unsigned int i = 0; i < 3; ++i) {
        pages[i] = lv_obj_create(screen);
        lv_obj_remove_style_all(pages[i]);
        lv_obj_set_size(pages[i], 320, 240);
        lv_obj_add_flag(pages[i], LV_OBJ_FLAG_HIDDEN);
    }
    add_panel(pages[WEATHER_CURRENT], 4, 2, 312, 44, 0x174A60);
    add_panel(pages[WEATHER_CURRENT], 4, 50, 312, 186, 0x202440);
    add_panel(pages[WEATHER_CURRENT], 10, 58, 3, 26, 0xFFBD59);
    make_label(pages[WEATHER_CURRENT], 12, 6, "METEO MONTPELLIER", 0x42D9FF);
    clock_label = make_label(pages[WEATHER_CURRENT], 255, 6, "--:--", 0x8FE388);
    weather_status = make_label(pages[WEATHER_CURRENT], 12, 26, "Wi-Fi requis", 0xB4C7D3);
    weather_now = make_label(pages[WEATHER_CURRENT], 14, 57, "-- C", 0xFFE873);
    lv_obj_set_style_text_font(weather_now, &lv_font_montserrat_20, 0);
    lv_obj_set_size(weather_now, 290, lv_font_montserrat_20.line_height);
    lv_label_set_long_mode(weather_now, LV_LABEL_LONG_DOT);
    weather_details =
        make_label(pages[WEATHER_CURRENT], 14, 92, "En attente des donnees", 0xDDE7EE);
    lv_obj_set_width(weather_details, 290);
    lv_label_set_long_mode(weather_details, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_line_space(weather_details, 6, 0);

    add_panel(pages[WEATHER_FORECAST], 4, 2, 312, 22, 0x443365);
    make_label(pages[WEATHER_FORECAST], 12, 6, "PREVISIONS 7 JOURS", 0x42D9FF);
    for (int i = 0; i < FORECAST_DAYS; ++i) {
        add_panel(pages[WEATHER_FORECAST], 4, 27 + i * 30, 312, 27,
                  i % 2 == 0 ? 0x1C2944 : 0x26263F);
        forecast_accents[i] = add_panel(pages[WEATHER_FORECAST], 8, 32 + i * 30, 3, 17, 0x6E85A3);
        forecast_labels[i] = make_label(pages[WEATHER_FORECAST], 16, 34 + i * 30, "--", 0xDDE7EE);
        lv_obj_set_size(forecast_labels[i], 288, lv_font_montserrat_12.line_height);
        lv_label_set_long_mode(forecast_labels[i], LV_LABEL_LONG_DOT);
    }
    satellite_image = lv_image_create(pages[WEATHER_SATELLITE]);
    lv_obj_set_size(satellite_image, SAT_WIDTH, SAT_HEIGHT);
    lv_obj_align(satellite_image, LV_ALIGN_TOP_LEFT, 0, 24);
    add_panel(pages[WEATHER_SATELLITE], 4, 2, 312, 20, 0x174A60);
    satellite_status =
        make_label(pages[WEATHER_SATELLITE], 12, 5, "Satellite: en attente", 0xFFE873);
    lv_obj_set_size(satellite_status, 296, lv_font_montserrat_12.line_height);
    lv_label_set_long_mode(satellite_status, LV_LABEL_LONG_DOT);
    add_panel(pages[WEATHER_SATELLITE], 4, 216, 312, 22, 0x443365);
    make_label(pages[WEATHER_SATELLITE], 12, 220, "EUMETSAT  |  EUROPE", 0xE2B8FF);
    lv_timer_create(satellite_animation, 400, NULL);
}

void weather_show(weather_view_t view) {
    for (int i = 0; i < 3; ++i) {
        lv_obj_set_flag(pages[i], LV_OBJ_FLAG_HIDDEN, view != i);
    }
    if (view == WEATHER_CURRENT || view == WEATHER_FORECAST) {
        xEventGroupSetBits(events, WEATHER_VISIBLE);
    } else {
        xEventGroupClearBits(events, WEATHER_VISIBLE);
    }
    if (view == WEATHER_SATELLITE) {
        if (!(xEventGroupGetBits(events) & WIFI_ONLINE)) {
            lv_label_set_text(satellite_status, "Satellite: Wi-Fi requis");
        }
        xEventGroupSetBits(events, SATELLITE_VISIBLE | SATELLITE_REQUEST);
    } else {
        xEventGroupClearBits(events, SATELLITE_VISIBLE);
    }
}

void weather_set_connected(bool connected) {
    if (connected) {
        esp_err_t err = esp_netif_sntp_start();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "SNTP start failed: %s", esp_err_to_name(err));
        }
        xEventGroupSetBits(events, WIFI_ONLINE);
    } else {
        xEventGroupClearBits(events, WIFI_ONLINE);
    }
}

void weather_set_wifi_error(int reason) {
    if (lvgl_port_lock(0)) {
        char text[48];
        snprintf(text, sizeof(text), "Wi-Fi: echec (code %d)", reason);
        lv_label_set_text(weather_status, text);
        lvgl_port_unlock();
    } else {
        ESP_LOGW(TAG, "Cannot display Wi-Fi connection error");
    }
}

static esp_err_t receive_data(esp_http_client_event_t* event) {
    if (event->event_id != HTTP_EVENT_ON_DATA || event->data_len <= 0) {
        return ESP_OK;
    }
    response_t* response = event->user_data;
    size_t length = (size_t)event->data_len;
    if (length > response->limit - response->size) {
        response->failed = true;
        return ESP_FAIL;
    }
    size_t needed = response->size + length + 1;
    if (needed > response->capacity) {
        size_t capacity = response->capacity ? response->capacity : 4096;
        while (capacity < needed) {
            capacity *= 2;
        }
        uint8_t* data = heap_caps_realloc(response->data, capacity, MALLOC_CAP_8BIT);
        if (!data) {
            response->failed = true;
            return ESP_ERR_NO_MEM;
        }
        response->data = data;
        response->capacity = capacity;
    }
    memcpy(response->data + response->size, event->data, length);
    response->size += length;
    response->data[response->size] = 0;
    return ESP_OK;
}

static bool download(const char* url, response_t* response) {
    const esp_http_client_config_t config = {
        .url = url,
        .event_handler = receive_data,
        .user_data = response,
        .timeout_ms = 20000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "Cannot create HTTP client");
        return false;
    }
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    if (err != ESP_OK || status != 200 || response->failed || !response->data) {
        ESP_LOGW(TAG, "Download failed: %s, HTTP %d", esp_err_to_name(err), status);
        return false;
    }
    return true;
}

static const char* condition(int code) {
    if (code == 0)
        return "Soleil";
    if (code == 1)
        return "Peu nuageux";
    if (code == 2)
        return "Nuageux";
    if (code == 3)
        return "Couvert";
    if (code == 45 || code == 48)
        return "Brouillard";
    if (code >= 51 && code <= 57)
        return "Bruine";
    if ((code >= 61 && code <= 67) || (code >= 80 && code <= 82))
        return "Pluie";
    if ((code >= 71 && code <= 77) || code == 85 || code == 86)
        return "Neige";
    if (code >= 95 && code <= 99)
        return "Orage";
    return "Variable";
}

static uint32_t condition_color(int code) {
    if (code <= 1)
        return 0xFFC65C;
    if (code == 2 || code == 3 || code == 45 || code == 48)
        return 0xA6D8F4;
    if ((code >= 51 && code <= 67) || (code >= 80 && code <= 82))
        return 0x59BFFF;
    if ((code >= 71 && code <= 77) || code == 85 || code == 86)
        return 0xD7F2FF;
    if (code >= 95)
        return 0xE8A6FF;
    return 0xA6D8F4;
}

static bool json_number(const cJSON* object, const char* name, double* value) {
    const cJSON* item = cJSON_GetObjectItemCaseSensitive(object, name);
    if (!cJSON_IsNumber(item) || !isfinite(item->valuedouble))
        return false;
    *value = item->valuedouble;
    return true;
}

static bool array_number(const cJSON* object, const char* name, int index, double* value) {
    const cJSON* array = cJSON_GetObjectItemCaseSensitive(object, name);
    const cJSON* item = cJSON_GetArrayItem(array, index);
    if (!cJSON_IsArray(array) || !cJSON_IsNumber(item) || !isfinite(item->valuedouble))
        return false;
    *value = item->valuedouble;
    return true;
}

static bool update_weather(void) {
    static const char url[] =
        "https://api.open-meteo.com/v1/forecast?latitude=43.6108&longitude=3.8767"
        "&current=temperature_2m,relative_humidity_2m,apparent_temperature,weather_code,"
        "wind_speed_10m,uv_index,is_day,precipitation"
        "&daily=weather_code,temperature_2m_max,temperature_2m_min,precipitation_probability_max,"
        "uv_index_max&forecast_days=7&hourly=precipitation,precipitation_probability"
        "&forecast_hours=48&timezone=Europe%2FParis";
    response_t response = {.limit = 16384};
    bool ok = download(url, &response);
    cJSON* root = ok ? cJSON_ParseWithLength((char*)response.data, response.size) : NULL;
    heap_caps_free(response.data);
    const cJSON* current = cJSON_GetObjectItemCaseSensitive(root, "current");
    const cJSON* daily = cJSON_GetObjectItemCaseSensitive(root, "daily");
    const cJSON* hourly = cJSON_GetObjectItemCaseSensitive(root, "hourly");
    double temp, apparent, humidity, wind, uv, uv_max, code, precipitation;
    forecast_t forecast[FORECAST_DAYS] = {0};
    ok = cJSON_IsObject(current) && cJSON_IsObject(daily) && cJSON_IsObject(hourly) &&
         json_number(current, "temperature_2m", &temp) &&
         json_number(current, "apparent_temperature", &apparent) &&
         json_number(current, "relative_humidity_2m", &humidity) &&
         json_number(current, "wind_speed_10m", &wind) && json_number(current, "uv_index", &uv) &&
         json_number(current, "weather_code", &code) &&
         json_number(current, "precipitation", &precipitation) &&
         array_number(daily, "uv_index_max", 0, &uv_max) && uv_max >= 0 && uv_max <= 50 &&
         temp >= -100 && temp <= 100 && apparent >= -100 && apparent <= 100 && humidity >= 0 &&
         humidity <= 100 && wind >= 0 && wind <= 500 && uv >= 0 && uv <= 50 && code >= 0 &&
         code <= 99 && precipitation >= 0 && precipitation <= 1000;
    const cJSON* dates = cJSON_GetObjectItemCaseSensitive(daily, "time");
    for (int i = 0; ok && i < FORECAST_DAYS; ++i) {
        const cJSON* date = cJSON_GetArrayItem(dates, i);
        double day_code;
        ok = cJSON_IsString(date) && strlen(date->valuestring) == 10 &&
             array_number(daily, "weather_code", i, &day_code) &&
             array_number(daily, "temperature_2m_min", i, &forecast[i].min) &&
             array_number(daily, "temperature_2m_max", i, &forecast[i].max) &&
             array_number(daily, "precipitation_probability_max", i, &forecast[i].rain) &&
             day_code >= 0 && day_code <= 99 && forecast[i].min >= -100 && forecast[i].min <= 100 &&
             forecast[i].max >= -100 && forecast[i].max <= 100 && forecast[i].rain >= 0 &&
             forecast[i].rain <= 100;
        if (ok) {
            memcpy(forecast[i].date, date->valuestring, 11);
            forecast[i].code = (int)day_code;
        }
    }
    const cJSON* current_time = cJSON_GetObjectItemCaseSensitive(current, "time");
    const cJSON* hours = cJSON_GetObjectItemCaseSensitive(hourly, "time");
    int first_hour = -1;
    if (ok && cJSON_IsString(current_time) && strlen(current_time->valuestring) >= 13) {
        for (int i = 0; i < cJSON_GetArraySize(hours); ++i) {
            const cJSON* hour = cJSON_GetArrayItem(hours, i);
            if (cJSON_IsString(hour) &&
                strncmp(hour->valuestring, current_time->valuestring, 13) == 0) {
                first_hour = i;
                break;
            }
        }
    }
    double rain_max = 0;
    int first_rain = -1;
    if (first_hour < 0)
        ok = false;
    for (int i = 0; ok && i < 24; ++i) {
        double probability, amount;
        ok = array_number(hourly, "precipitation_probability", first_hour + i, &probability) &&
             array_number(hourly, "precipitation", first_hour + i, &amount) && probability >= 0 &&
             probability <= 100 && amount >= 0 && amount <= 1000;
        if (ok && probability > rain_max)
            rain_max = probability;
        if (ok && first_rain < 0 && amount >= 0.1)
            first_rain = i;
    }
    if (lvgl_port_lock(0)) {
        if (ok) {
            char text[320];
            lv_label_set_text(weather_status, "Mise a jour OK");
            snprintf(text, sizeof(text), "%.0f C  %s", temp, condition((int)code));
            lv_label_set_text(weather_now, text);
            lv_obj_set_style_text_color(weather_now, lv_color_hex(condition_color((int)code)), 0);
            char rain_text[48];
            if (precipitation >= 0.1) {
                snprintf(rain_text, sizeof(rain_text), "en cours");
            } else if (first_rain >= 0) {
                snprintf(rain_text, sizeof(rain_text), "vers +%dh, risque %.0f%%", first_rain,
                         rain_max);
            } else {
                snprintf(rain_text, sizeof(rain_text), "risque %.0f%%", rain_max);
            }
            snprintf(text, sizeof(text),
                     "Ressenti %.0f C   Humidite %.0f%%\nMin %.0f C   Max %.0f C\nVent %.0f km/h   "
                     "UV %.1f (max %.1f)\nPluie actuelle %.1f mm\nPluie 24h: %s",
                     apparent, humidity, forecast[0].min, forecast[0].max, wind, uv, uv_max,
                     precipitation, rain_text);
            lv_label_set_text(weather_details, text);
            for (int i = 0; i < FORECAST_DAYS; ++i) {
                snprintf(text, sizeof(text), "%s  %-12s  %.0f / %.0f C  pluie %.0f%%",
                         forecast[i].date + 5, condition(forecast[i].code), forecast[i].min,
                         forecast[i].max, forecast[i].rain);
                lv_label_set_text(forecast_labels[i], text);
                lv_obj_set_style_bg_color(forecast_accents[i],
                                          lv_color_hex(condition_color(forecast[i].code)), 0);
            }
        } else {
            lv_label_set_text(weather_status, "Meteo indisponible");
        }
        lvgl_port_unlock();
    } else {
        ESP_LOGW(TAG, "Cannot update weather display");
    }
    if (!ok)
        ESP_LOGW(TAG, "Weather data invalid or unavailable");
    cJSON_Delete(root);
    return ok;
}

static uint32_t read_be32(const uint8_t* data) {
    return ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) | ((uint32_t)data[2] << 8) |
           data[3];
}

static uint8_t paeth(uint8_t a, uint8_t b, uint8_t c) {
    int p = (int)a + b - c;
    int pa = abs(p - a), pb = abs(p - b), pc = abs(p - c);
    return pa <= pb && pa <= pc ? a : (pb <= pc ? b : c);
}

static bool decode_satellite(const uint8_t* png, size_t length, uint16_t* output) {
    static const uint8_t signature[] = {0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a};
    if (length < sizeof(signature) || memcmp(png, signature, sizeof(signature)) != 0)
        return false;
    const size_t stride = SAT_WIDTH + 1;
    const size_t raw_size = stride * SAT_HEIGHT;
    uint8_t* raw = heap_caps_malloc(raw_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    tinfl_decompressor* inflater = heap_caps_malloc(sizeof(*inflater), MALLOC_CAP_8BIT);
    uint8_t palette[256 * 3] = {0};
    size_t palette_entries = 0, raw_used = 0, position = sizeof(signature);
    bool header = false, done = false, failed = !raw || !inflater;
    if (!failed)
        tinfl_init(inflater);
    while (!failed && position + 12 <= length) {
        uint32_t size = read_be32(png + position);
        const uint8_t* type = png + position + 4;
        const uint8_t* data = png + position + 8;
        if (size > length - position - 12) {
            failed = true;
            break;
        }
        if (memcmp(type, "IHDR", 4) == 0) {
            header = size == 13 && read_be32(data) == SAT_WIDTH &&
                     read_be32(data + 4) == SAT_HEIGHT && data[8] == 8 && data[9] == 3 &&
                     data[10] == 0 && data[11] == 0 && data[12] == 0;
            failed = !header;
        } else if (memcmp(type, "PLTE", 4) == 0) {
            if (size == 0 || size > sizeof(palette) || size % 3 != 0) {
                failed = true;
            } else {
                memcpy(palette, data, size);
                palette_entries = size / 3;
            }
        } else if (memcmp(type, "IDAT", 4) == 0 && header && !done) {
            size_t input_size = size, output_size = raw_size - raw_used;
            tinfl_status status =
                tinfl_decompress(inflater, data, &input_size, raw, raw + raw_used, &output_size,
                                 TINFL_FLAG_PARSE_ZLIB_HEADER | TINFL_FLAG_HAS_MORE_INPUT |
                                     TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
            raw_used += output_size;
            failed = status < TINFL_STATUS_DONE || input_size != size;
            done = status == TINFL_STATUS_DONE;
        } else if (memcmp(type, "IEND", 4) == 0) {
            break;
        }
        position += 12 + size;
    }
    bool ok = !failed && header && done && raw_used == raw_size && palette_entries > 0;
    for (int y = 0; ok && y < SAT_HEIGHT; ++y) {
        uint8_t* row = raw + (size_t)y * stride;
        uint8_t* pixels = row + 1;
        const uint8_t* previous = y ? pixels - stride : NULL;
        if (row[0] > 4) {
            ok = false;
            break;
        }
        for (int x = 0; x < SAT_WIDTH; ++x) {
            uint8_t a = x ? pixels[x - 1] : 0;
            uint8_t b = previous ? previous[x] : 0;
            uint8_t c = x && previous ? previous[x - 1] : 0;
            switch (row[0]) {
                case 1:
                    pixels[x] += a;
                    break;
                case 2:
                    pixels[x] += b;
                    break;
                case 3:
                    pixels[x] += (a + b) / 2;
                    break;
                case 4:
                    pixels[x] += paeth(a, b, c);
                    break;
                default:
                    break;
            }
            if (pixels[x] >= palette_entries) {
                ok = false;
                break;
            }
            const uint8_t* color = &palette[pixels[x] * 3];
            output[y * SAT_WIDTH + x] =
                (uint16_t)(((color[0] & 0xf8) << 8) | ((color[1] & 0xfc) << 3) | (color[2] >> 3));
        }
    }
    heap_caps_free(inflater);
    heap_caps_free(raw);
    return ok;
}

static bool daylight(time_t now) {
    struct tm utc;
    gmtime_r(&now, &utc);
    const double pi = 3.14159265358979323846;
    double gamma = 2.0 * pi * utc.tm_yday / 365.0;
    double eq = 229.18 * (0.000075 + 0.001868 * cos(gamma) - 0.032077 * sin(gamma) -
                          0.014615 * cos(2 * gamma) - 0.040849 * sin(2 * gamma));
    double decl = 0.006918 - 0.399912 * cos(gamma) + 0.070257 * sin(gamma) -
                  0.006758 * cos(2 * gamma) + 0.000907 * sin(2 * gamma) -
                  0.002697 * cos(3 * gamma) + 0.00148 * sin(3 * gamma);
    double lat = 43.6119 * pi / 180.0;
    double angle = cos(90.833 * pi / 180.0) / (cos(lat) * cos(decl)) - tan(lat) * tan(decl);
    if (angle < -1.0 || angle > 1.0) {
        ESP_LOGW(TAG, "Cannot calculate daylight");
        return false;
    }
    double noon = 720.0 - 4.0 * 3.8772 - eq;
    double daylight_half = 4.0 * acos(angle) * 180.0 / pi;
    double minutes = utc.tm_hour * 60.0 + utc.tm_min;
    return minutes >= noon - daylight_half && minutes < noon + daylight_half;
}

static void satellite_message(const char* message) {
    if (lvgl_port_lock(0)) {
        lv_label_set_text(satellite_status, message);
        lvgl_port_unlock();
    } else {
        ESP_LOGW(TAG, "Cannot update satellite display");
    }
}

static uint8_t* satellite_frame(time_t timestamp, const char* layer) {
    struct tm utc;
    gmtime_r(&timestamp, &utc);
    char url[512];
    int len =
        snprintf(url, sizeof(url),
                 "https://view.eumetsat.int/geoserver/ows?service=WMS&version=1.3.0"
                 "&request=GetMap&layers=%s,backgrounds:ne_10m_coastline,"
                 "backgrounds:ne_boundary_lines_land&styles=raster,,&crs=CRS:84"
                 "&bbox=-14,35,30,61&width=320&height=190&format=image/png8"
                 "&time=%04d-%02d-%02dT%02d:%02d:00.000Z",
                 layer, utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday, utc.tm_hour, utc.tm_min);
    if (len < 0 || (size_t)len >= sizeof(url)) {
        ESP_LOGE(TAG, "Satellite URL too long");
        return NULL;
    }
    response_t response = {.limit = SAT_MAX_BYTES};
    bool ok = download(url, &response);
    uint8_t* pixels = NULL;
    if (ok) {
        pixels = heap_caps_malloc(SAT_WIDTH * SAT_HEIGHT * sizeof(uint16_t),
                                  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        ok = pixels && decode_satellite(response.data, response.size, (uint16_t*)pixels);
    }
    heap_caps_free(response.data);
    if (!ok) {
        ESP_LOGW(TAG, "Satellite frame unavailable or invalid");
        heap_caps_free(pixels);
        return NULL;
    }
    return pixels;
}

static bool update_satellite(void) {
    time_t now;
    time(&now);
    if (now < 1700000000) {
        satellite_message("Satellite: attente de l'heure");
        return false;
    }
    bool infrared = !daylight(now);
    const char* layer = infrared ? "msg_fes:ir108" : "msg_fes:rgb_natural";
    uint8_t* frames[SAT_FRAMES] = {0};
    time_t times[SAT_FRAMES] = {0};
    unsigned int count = 0;
    time_t base = ((now - 600) / 900) * 900;
    for (int i = 0;
         i < SAT_FRAMES && (xEventGroupGetBits(events) & (WIFI_ONLINE | SATELLITE_VISIBLE)) ==
                               (WIFI_ONLINE | SATELLITE_VISIBLE);
         ++i) {
        char text[48];
        snprintf(text, sizeof(text), "Satellite: chargement %d/%d", i + 1, SAT_FRAMES);
        satellite_message(text);
        time_t frame_time = base - (time_t)i * 1800;
        uint8_t* pixels = satellite_frame(frame_time, layer);
        if (!pixels && i == 0 &&
            (xEventGroupGetBits(events) & (WIFI_ONLINE | SATELLITE_VISIBLE)) ==
                (WIFI_ONLINE | SATELLITE_VISIBLE)) {
            base -= 900;
            frame_time = base;
            pixels = satellite_frame(frame_time, layer);
        }
        if (pixels) {
            frames[count] = pixels;
            times[count++] = frame_time;
        }
    }
    if (!count) {
        satellite_message("Satellite indisponible");
        return false;
    }
    if (!lvgl_port_lock(0)) {
        ESP_LOGW(TAG, "Cannot display satellite frames");
        for (unsigned int i = 0; i < count; ++i)
            heap_caps_free(frames[i]);
        return false;
    }
    uint8_t* old_frames[SAT_FRAMES];
    memcpy(old_frames, sat_frames, sizeof(old_frames));
    memset(sat_frames, 0, sizeof(sat_frames));
    for (int i = 0; i < SAT_FRAMES; ++i) {
        lv_image_cache_drop(&sat_images[i]);
    }
    for (unsigned int i = 0; i < count; ++i) {
        unsigned int slot = count - 1 - i;
        sat_frames[slot] = frames[i];
        sat_times[slot] = times[i];
        sat_images[slot] = (lv_image_dsc_t){
            .header = {.magic = LV_IMAGE_HEADER_MAGIC,
                       .cf = LV_COLOR_FORMAT_RGB565,
                       .w = SAT_WIDTH,
                       .h = SAT_HEIGHT,
                       .stride = SAT_WIDTH * sizeof(uint16_t)},
            .data_size = SAT_WIDTH * SAT_HEIGHT * sizeof(uint16_t),
            .data = frames[i],
        };
    }
    sat_count = count;
    sat_index = 0;
    sat_hold = 0;
    sat_infrared = infrared;
    lv_image_set_src(satellite_image, &sat_images[0]);
    lv_label_set_text(satellite_status, infrared ? "Meteosat IR108" : "Meteosat RGB");
    lvgl_port_unlock();
    for (int i = 0; i < SAT_FRAMES; ++i)
        heap_caps_free(old_frames[i]);
    return true;
}

static void weather_task(void* arg) {
    (void)arg;
    bool was_online = false, weather_loaded = false, weather_attempted = false;
    bool satellite_loaded = false;
    TickType_t last_weather = 0, last_satellite = 0;
    for (;;) {
        EventBits_t bits = xEventGroupGetBits(events);
        bool online = (bits & WIFI_ONLINE) != 0;
        time_t now;
        time(&now);
        TickType_t now_ticks = xTaskGetTickCount();
        if (online && (bits & WEATHER_VISIBLE) && now < 1700000000) {
            if (lvgl_port_lock(0)) {
                if (strcmp(lv_label_get_text(weather_status), "Attente de l'heure") != 0) {
                    lv_label_set_text(weather_status, "Attente de l'heure");
                }
                lvgl_port_unlock();
            } else {
                ESP_LOGW(TAG, "Cannot display time synchronization status");
            }
        }
        if (online && (bits & WEATHER_VISIBLE) && now >= 1700000000 &&
            (!weather_attempted || !was_online ||
             now_ticks - last_weather >= pdMS_TO_TICKS(weather_loaded ? 300000 : 30000))) {
            weather_loaded = update_weather();
            weather_attempted = true;
            last_weather = xTaskGetTickCount();
        }
        bits = xEventGroupGetBits(events);
        online = (bits & WIFI_ONLINE) != 0;
        now_ticks = xTaskGetTickCount();
        if (online && (bits & SATELLITE_VISIBLE) &&
            ((bits & SATELLITE_REQUEST) || !was_online ||
             now_ticks - last_satellite >= pdMS_TO_TICKS(satellite_loaded ? 1800000 : 30000))) {
            xEventGroupClearBits(events, SATELLITE_REQUEST);
            satellite_loaded = update_satellite();
            last_satellite = xTaskGetTickCount();
        }
        time(&now);
        if (lvgl_port_lock(0)) {
            char text[16] = "--:--";
            if (now >= 1700000000) {
                struct tm local;
                localtime_r(&now, &local);
                strftime(text, sizeof(text), "%H:%M", &local);
            }
            if (strcmp(lv_label_get_text(clock_label), text) != 0)
                lv_label_set_text(clock_label, text);
            lvgl_port_unlock();
        }
        was_online = online;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void weather_start(void) {
    setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);
    tzset();
    esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    config.start = false;
    ESP_ERROR_CHECK(esp_netif_sntp_init(&config));
    BaseType_t result = xTaskCreate(weather_task, "weather", 12288, NULL, 4, NULL);
    ESP_ERROR_CHECK(result == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
