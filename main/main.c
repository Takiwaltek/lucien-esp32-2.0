#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/spi_common.h"
#include "esp_check.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_event.h"
#include "esp_lcd_ili9341.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/util/util.h"
#include "lvgl.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"
#include "radio.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "weather.h"

#include "host/ble_hs.h"

#define TAG "lucien-esp32"

#define LCD_HOST SPI2_HOST
#define LCD_CLK_PIN GPIO_NUM_12
#define LCD_MOSI_PIN GPIO_NUM_11
#define LCD_DC_PIN GPIO_NUM_46
#define LCD_CS_PIN GPIO_NUM_10
#define LCD_BACKLIGHT_PIN GPIO_NUM_45
#define BUTTON_PIN GPIO_NUM_0
#define AUDIO_PA_ENABLE_PIN GPIO_NUM_1
#define AUDIO_I2C_SCL_PIN GPIO_NUM_15
#define AUDIO_I2C_SDA_PIN GPIO_NUM_16
#define AUDIO_I2S_MCLK_PIN GPIO_NUM_4
#define AUDIO_I2S_BCLK_PIN GPIO_NUM_5
#define AUDIO_I2S_WS_PIN GPIO_NUM_7
#define AUDIO_I2S_DOUT_PIN GPIO_NUM_8
#define AUDIO_I2S_DIN_PIN GPIO_NUM_6
#define AUDIO_SAMPLE_RATE 24000

#define LCD_H_RES 320
#define LCD_V_RES 240
#define MAX_AP_RECORDS 32
#define WIFI_ROWS_PER_PAGE 10
#define MAX_BLE_DEVICES 32
#define BLE_ROWS_PER_PAGE 10
#define GRAPH_POINTS 40
#define BLE_SCAN_DURATION_MS 1500

typedef struct {
    ble_addr_t addr;
    char name[32];
    bool name_complete;
    int8_t rssi;
} ble_device_t;

typedef enum {
    PAGE_LISTS,
    PAGE_GRAPHS,
    PAGE_WEATHER,
    PAGE_FORECAST,
    PAGE_SATELLITE,
    PAGE_RADIO,
} page_t;

static const ili9341_lcd_init_cmd_t lcd_init_cmds[] = {
    {0xCF, (uint8_t[]){0x00, 0xC1, 0x30}, 3, 0},
    {0xED, (uint8_t[]){0x64, 0x03, 0x12, 0x81}, 4, 0},
    {0xE8, (uint8_t[]){0x85, 0x00, 0x78}, 3, 0},
    {0xCB, (uint8_t[]){0x39, 0x2C, 0x00, 0x34, 0x02}, 5, 0},
    {0xF7, (uint8_t[]){0x20}, 1, 0},
    {0xEA, (uint8_t[]){0x00, 0x00}, 2, 0},
    {0xC0, (uint8_t[]){0x13}, 1, 0},
    {0xC1, (uint8_t[]){0x13}, 1, 0},
    {0xC5, (uint8_t[]){0x22, 0x35}, 2, 0},
    {0xC7, (uint8_t[]){0xBD}, 1, 0},
    {0, (uint8_t[]){0}, 0x11, 0},
    {0x36, (uint8_t[]){0x08}, 1, 0},
    {0xB6, (uint8_t[]){0x0A, 0xA2}, 2, 0},
    {0x3A, (uint8_t[]){0x55}, 1, 0},
    {0xF6, (uint8_t[]){0x01, 0x30}, 2, 0},
    {0xB1, (uint8_t[]){0x00, 0x1B}, 2, 0},
    {0xF2, (uint8_t[]){0x00}, 1, 0},
    {0x26, (uint8_t[]){0x01}, 1, 0},
    {0xE0,
     (uint8_t[]){0x0F, 0x35, 0x31, 0x0B, 0x0E, 0x06, 0x49, 0xA7, 0x33, 0x07, 0x0F, 0x03, 0x0C, 0x0A,
                 0x00},
     15, 0},
    {0xE1,
     (uint8_t[]){0x00, 0x0A, 0x0F, 0x04, 0x11, 0x08, 0x36, 0x58, 0x4D, 0x07, 0x10, 0x0C, 0x32, 0x34,
                 0x0F},
     15, 0},
    {0, (uint8_t[]){0}, 0x11, 0},
    {0, (uint8_t[]){0}, 0x29, 0},
};

static lv_obj_t* lists_page;
static lv_obj_t* graphs_page;
static lv_obj_t* wifi_status_label;
static lv_obj_t* wifi_graph_status_label;
static lv_obj_t* wifi_graph_signal_label;
static lv_obj_t* wifi_graph_gauge;
static lv_obj_t* wifi_row_labels[WIFI_ROWS_PER_PAGE];
static lv_obj_t* wifi_rssi_labels[WIFI_ROWS_PER_PAGE];
static lv_obj_t* wifi_signal_bars[WIFI_ROWS_PER_PAGE];
static lv_obj_t* ble_status_label;
static lv_obj_t* ble_signal_label;
static lv_obj_t* ble_graph_gauge;
static lv_obj_t* ble_devices_status_label;
static lv_obj_t* ble_device_labels[BLE_ROWS_PER_PAGE];
static lv_obj_t* wifi_chart;
static lv_obj_t* ble_chart;
static lv_chart_series_t* wifi_chart_series;
static lv_chart_series_t* ble_chart_series;
static wifi_ap_record_t wifi_ap_records[MAX_AP_RECORDS];
static wifi_ap_record_t wifi_scan_records[MAX_AP_RECORDS];
static ble_device_t ble_scan_devices[MAX_BLE_DEVICES];
static ble_device_t ble_devices[MAX_BLE_DEVICES];
static portMUX_TYPE ble_scan_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile bool wifi_connected;
static bool wifi_connecting;
static bool wifi_disconnecting;
static bool wifi_weather_requested;
static bool wifi_scan_running;
static bool wifi_credentials_valid;
static bool radio_page_active;
static volatile bool ble_connected;
static volatile bool ble_scan_running;
static uint16_t ble_scan_count;
static uint16_t ble_device_count;
static unsigned int ble_signal_score;
static uint16_t wifi_ap_count;
static unsigned int wifi_signal_score;
static bool wifi_scan_failed;
static unsigned int list_page;
static page_t active_page;
static uint8_t ble_addr_type;
static esp_codec_dev_handle_t audio_device;
static SemaphoreHandle_t audio_mutex;
static int16_t button_samples[AUDIO_SAMPLE_RATE / 10];

static void update_display(void);
static void update_display_locked(void);
static void record_wifi_sample(const wifi_ap_record_t* records, uint16_t count, bool scan_failed);
static void record_ble_sample(void);
static void ble_advertise(void);

static void record_ble_device(const struct ble_gap_disc_desc* disc) {
    struct ble_hs_adv_fields fields;
    int parse_result = ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data);
    if (parse_result != 0) {
        ESP_LOGD(TAG, "Invalid BLE advertisement: %d", parse_result);
    }

    portENTER_CRITICAL(&ble_scan_lock);
    uint16_t index = 0;
    while (index < ble_scan_count && (ble_scan_devices[index].addr.type != disc->addr.type ||
                                      memcmp(ble_scan_devices[index].addr.val, disc->addr.val,
                                             sizeof(disc->addr.val)) != 0)) {
        index++;
    }
    if (index == ble_scan_count) {
        if (ble_scan_count < MAX_BLE_DEVICES) {
            ble_scan_count++;
        } else if (parse_result == 0 && fields.name && fields.name_len > 0) {
            for (uint16_t i = 0; i < ble_scan_count; ++i) {
                if (!ble_scan_devices[i].name[0]) {
                    index = i;
                    break;
                }
            }
        }
        if (index < ble_scan_count) {
            memset(&ble_scan_devices[index], 0, sizeof(ble_scan_devices[index]));
            ble_scan_devices[index].addr = disc->addr;
            ble_scan_devices[index].rssi = 127;
        }
    }
    if (index < ble_scan_count) {
        ble_device_t* device = &ble_scan_devices[index];
        if (disc->rssi != 127) {
            device->rssi = disc->rssi;
        }
        if (parse_result == 0 && fields.name && fields.name_len > 0 &&
            (!device->name_complete || fields.name_is_complete)) {
            size_t length = fields.name_len;
            if (length >= sizeof(device->name)) {
                length = sizeof(device->name) - 1;
            }
            for (size_t i = 0; i < length; ++i) {
                uint8_t c = fields.name[i];
                device->name[i] = c < 32 || c == 127 ? '?' : (char)c;
            }
            device->name[length] = '\0';
            device->name_complete = fields.name_is_complete;
        }
    }
    portEXIT_CRITICAL(&ble_scan_lock);
}

static int ble_gap_event(struct ble_gap_event* event, void* arg) {
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            ble_connected = event->connect.status == 0;
            update_display();
            return 0;
        case BLE_GAP_EVENT_DISCONNECT:
            ble_connected = false;
            update_display();
            ble_advertise();
            return 0;
        case BLE_GAP_EVENT_DISC:
            record_ble_device(&event->disc);
            return 0;
        case BLE_GAP_EVENT_DISC_COMPLETE:
            record_ble_sample();
            portENTER_CRITICAL(&ble_scan_lock);
            ble_scan_running = false;
            portEXIT_CRITICAL(&ble_scan_lock);
            if (!ble_connected) {
                ble_advertise();
            }
            return 0;
        default:
            return 0;
    }
}

static void ble_advertise(void) {
    struct ble_hs_adv_fields fields = {
        .flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP,
        .tx_pwr_lvl_is_present = 1,
        .tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO,
    };
    const char* name = "Lucien ESP32";
    fields.name = (uint8_t*)name;
    fields.name_len = strlen(name);
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "BLE advertisement data failed: %d", rc);
        return;
    }

    struct ble_gap_adv_params params = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
    };
    rc = ble_gap_adv_start(ble_addr_type, NULL, BLE_HS_FOREVER, &params, ble_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "BLE advertisement start failed: %d", rc);
    }
}

static void ble_host_sync(void) {
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "BLE address setup failed: %d", rc);
        return;
    }

    rc = ble_hs_id_infer_auto(0, &ble_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "BLE address type failed: %d", rc);
        return;
    }

    ble_advertise();
}

static void ble_host_reset(int reason) {
    ESP_LOGW(TAG, "BLE host reset: %d", reason);
    ble_connected = false;
    portENTER_CRITICAL(&ble_scan_lock);
    ble_scan_running = false;
    portEXIT_CRITICAL(&ble_scan_lock);
    update_display();
}

static void ble_host_task(void* parameter) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void init_bluetooth(void) {
    ESP_ERROR_CHECK(nimble_port_init());
    ble_svc_gap_device_name_set("Lucien ESP32");
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_hs_cfg.sync_cb = ble_host_sync;
    ble_hs_cfg.reset_cb = ble_host_reset;
    nimble_port_freertos_init(ble_host_task);
}

static void ble_scan_task(void* parameter) {
    const struct ble_gap_disc_params params = {
        .itvl = 0x20,
        .window = 0x20,
        .filter_duplicates = 0,
        .limited = 0,
        .passive = 0,
    };

    for (;;) {
        portENTER_CRITICAL(&ble_scan_lock);
        bool start_scan = !ble_connected && !ble_scan_running && !wifi_connecting &&
                          !wifi_disconnecting && !radio_page_active;
        if (start_scan) {
            ble_scan_count = 0;
            ble_scan_running = true;
        }
        portEXIT_CRITICAL(&ble_scan_lock);
        if (start_scan) {
            int rc = ble_gap_adv_stop();
            if (rc == 0) {
                rc =
                    ble_gap_disc(ble_addr_type, BLE_SCAN_DURATION_MS, &params, ble_gap_event, NULL);
            }
            if (rc != 0) {
                portENTER_CRITICAL(&ble_scan_lock);
                ble_scan_running = false;
                portEXIT_CRITICAL(&ble_scan_lock);
                ESP_LOGW(TAG, "BLE scan start failed: %d", rc);
                ble_advertise();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id,
                               void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t* disconnect = event_data;
        portENTER_CRITICAL(&ble_scan_lock);
        bool intentional = !wifi_weather_requested;
        wifi_connected = false;
        wifi_connecting = false;
        wifi_disconnecting = false;
        portEXIT_CRITICAL(&ble_scan_lock);
        ESP_LOGI(TAG, "Wi-Fi disconnected, reason %u", (unsigned int)disconnect->reason);
        weather_set_connected(false);
        radio_set_connected(false);
        if (!intentional) {
            weather_set_wifi_error(disconnect->reason);
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        portENTER_CRITICAL(&ble_scan_lock);
        wifi_connected = true;
        wifi_connecting = false;
        portEXIT_CRITICAL(&ble_scan_lock);
        weather_set_connected(true);
        radio_set_connected(true);
    }
    update_display();
}

static void init_wifi(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(
        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&config));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    if (CONFIG_LUCIEN_WIFI_SSID[0] != '\0') {
        wifi_config_t credentials = {0};
        size_t ssid_length = strlen(CONFIG_LUCIEN_WIFI_SSID);
        size_t password_length = strlen(CONFIG_LUCIEN_WIFI_PASSWORD);
        if (ssid_length > sizeof(credentials.sta.ssid) ||
            password_length > sizeof(credentials.sta.password)) {
            ESP_LOGE(TAG, "Configured Wi-Fi credentials exceed the supported length");
        } else {
            memcpy(credentials.sta.ssid, CONFIG_LUCIEN_WIFI_SSID, ssid_length);
            memcpy(credentials.sta.password, CONFIG_LUCIEN_WIFI_PASSWORD, password_length);
            ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &credentials));
            wifi_credentials_valid = true;
        }
    }
    ESP_ERROR_CHECK(esp_wifi_start());
}

static void wifi_connect_task(void* parameter) {
    (void)parameter;
    bool was_requested = false;
    bool attempted = false;
    TickType_t last_attempt = 0;
    TickType_t disconnect_started = 0;
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        portENTER_CRITICAL(&ble_scan_lock);
        bool requested = wifi_weather_requested;
        if (requested && !was_requested) {
            attempted = false;
        }
        bool timed_out = wifi_connecting && attempted && now - last_attempt >= pdMS_TO_TICKS(30000);
        bool start_disconnect =
            !wifi_disconnecting && (wifi_connected || wifi_connecting) && (!requested || timed_out);
        if (start_disconnect) {
            wifi_disconnecting = true;
            disconnect_started = now;
        }
        bool disconnect_stalled = wifi_disconnecting && !start_disconnect &&
                                  now - disconnect_started >= pdMS_TO_TICKS(30000);
        if (disconnect_stalled) {
            wifi_disconnecting = false;
        }
        bool start_connect = requested && !wifi_connected && wifi_credentials_valid &&
                             !wifi_connecting && !wifi_disconnecting && !ble_scan_running &&
                             !wifi_scan_running &&
                             (!attempted || now - last_attempt >= pdMS_TO_TICKS(30000));
        if (start_connect) {
            wifi_connecting = true;
        }
        portEXIT_CRITICAL(&ble_scan_lock);
        was_requested = requested;
        if (disconnect_stalled) {
            ESP_LOGW(TAG, "Wi-Fi disconnect event timed out; retrying");
        }
        if (start_disconnect) {
            if (timed_out && requested) {
                ESP_LOGW(TAG, "Wi-Fi connection timed out before obtaining an IP address");
            }
            esp_err_t err = esp_wifi_disconnect();
            if (err != ESP_OK) {
                portENTER_CRITICAL(&ble_scan_lock);
                wifi_disconnecting = false;
                portEXIT_CRITICAL(&ble_scan_lock);
                ESP_LOGW(TAG, "Wi-Fi disconnect failed: %s", esp_err_to_name(err));
            }
        }
        if (start_connect) {
            attempted = true;
            last_attempt = now;
            esp_err_t err = esp_wifi_connect();
            if (err != ESP_OK) {
                portENTER_CRITICAL(&ble_scan_lock);
                wifi_connecting = false;
                portEXIT_CRITICAL(&ble_scan_lock);
                ESP_LOGW(TAG, "Wi-Fi connection attempt failed: %s", esp_err_to_name(err));
                weather_set_wifi_error(err);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static uint16_t list_page_count(void) {
    uint16_t wifi_pages = (wifi_ap_count + WIFI_ROWS_PER_PAGE - 1) / WIFI_ROWS_PER_PAGE;
    uint16_t ble_pages = (ble_device_count + BLE_ROWS_PER_PAGE - 1) / BLE_ROWS_PER_PAGE;
    uint16_t pages = wifi_pages > ble_pages ? wifi_pages : ble_pages;
    return pages > 0 ? pages : 1;
}

static void set_label_text_if_changed(lv_obj_t* label, const char* text) {
    if (strcmp(lv_label_get_text(label), text) != 0) {
        lv_label_set_text(label, text);
    }
}

static unsigned int signal_weight(int rssi) {
    if (rssi <= -100) {
        return 0;
    }
    if (rssi >= -30) {
        return 70;
    }
    return (unsigned int)(rssi + 100);
}

static void update_display(void) {
    if (!wifi_status_label || !ble_status_label || !lvgl_port_lock(0)) {
        return;
    }

    update_display_locked();
    lvgl_port_unlock();
}

static void update_display_locked(void) {
    char wifi_status[48];
    char ble_status[40];
    char ble_signal[64];
    uint16_t page_count = list_page_count();
    if (list_page >= page_count) {
        list_page = page_count - 1;
    }
    if (wifi_scan_failed) {
        snprintf(wifi_status, sizeof(wifi_status), "Erreur scan %u/%u", list_page + 1,
                 (unsigned int)page_count);
    } else {
        snprintf(wifi_status, sizeof(wifi_status), "%u reseaux %u/%u", (unsigned int)wifi_ap_count,
                 list_page + 1, (unsigned int)page_count);
    }
    char wifi_graph_status[48];
    char wifi_graph_signal[64];
    if (wifi_scan_failed) {
        snprintf(wifi_graph_status, sizeof(wifi_graph_status), "Erreur scan");
        snprintf(wifi_graph_signal, sizeof(wifi_graph_signal), "Indisponible");
    } else if (wifi_ap_count == 0) {
        snprintf(wifi_graph_status, sizeof(wifi_graph_status), "Aucun reseau");
        snprintf(wifi_graph_signal, sizeof(wifi_graph_signal), "Score: 0%%");
    } else {
        snprintf(wifi_graph_status, sizeof(wifi_graph_status), "%u reseaux",
                 (unsigned int)wifi_ap_count);
        snprintf(wifi_graph_signal, sizeof(wifi_graph_signal), "Score: %u%%", wifi_signal_score);
    }
    uint16_t first_record = list_page * WIFI_ROWS_PER_PAGE;
    for (uint16_t row = 0; row < WIFI_ROWS_PER_PAGE; ++row) {
        uint16_t record_index = first_record + row;
        if (record_index < wifi_ap_count) {
            char ssid[sizeof(wifi_ap_records[record_index].ssid) + 1];
            memcpy(ssid, wifi_ap_records[record_index].ssid, sizeof(wifi_ap_records[0].ssid));
            ssid[sizeof(wifi_ap_records[0].ssid)] = '\0';
            if (ssid[0] == '\0') {
                snprintf(ssid, sizeof(ssid), "(sans nom)");
            }
            char rssi_text[16];
            snprintf(rssi_text, sizeof(rssi_text), "%d", wifi_ap_records[record_index].rssi);
            set_label_text_if_changed(wifi_row_labels[row], ssid);
            set_label_text_if_changed(wifi_rssi_labels[row], rssi_text);
            lv_obj_clear_flag(wifi_row_labels[row], LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_flag(wifi_rssi_labels[row], LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_flag(wifi_signal_bars[row], LV_OBJ_FLAG_HIDDEN);
            lv_bar_set_value(wifi_signal_bars[row], wifi_ap_records[record_index].rssi,
                             LV_ANIM_OFF);
        } else if (row == 0 && wifi_ap_count == 0) {
            set_label_text_if_changed(wifi_row_labels[row],
                                      wifi_scan_failed ? "Scan impossible" : "Aucun");
            lv_obj_clear_flag(wifi_row_labels[row], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(wifi_rssi_labels[row], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(wifi_signal_bars[row], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(wifi_row_labels[row], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(wifi_rssi_labels[row], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(wifi_signal_bars[row], LV_OBJ_FLAG_HIDDEN);
        }
    }
    snprintf(ble_status, sizeof(ble_status), "%u appareils%s", (unsigned int)ble_device_count,
             ble_connected ? " connecte" : "");
    snprintf(ble_signal, sizeof(ble_signal), "Score: %u%%", ble_signal_score);
    set_label_text_if_changed(wifi_status_label, wifi_status);
    set_label_text_if_changed(wifi_graph_status_label, wifi_graph_status);
    set_label_text_if_changed(wifi_graph_signal_label, wifi_graph_signal);
    set_label_text_if_changed(ble_status_label, ble_status);
    set_label_text_if_changed(ble_signal_label, ble_signal);
    char ble_devices_status[48];
    snprintf(ble_devices_status, sizeof(ble_devices_status), "%u appareils",
             (unsigned int)ble_device_count);
    set_label_text_if_changed(ble_devices_status_label, ble_devices_status);
    uint16_t first_device = list_page * BLE_ROWS_PER_PAGE;
    for (uint16_t row = 0; row < BLE_ROWS_PER_PAGE; ++row) {
        uint16_t index = first_device + row;
        if (index < ble_device_count) {
            char text[64];
            const ble_device_t* device = &ble_devices[index];
            if (device->name[0]) {
                snprintf(text, sizeof(text), "%s", device->name);
            } else {
                snprintf(text, sizeof(text), "Sans nom (%02X:%02X:%02X)", device->addr.val[2],
                         device->addr.val[1], device->addr.val[0]);
            }
            set_label_text_if_changed(ble_device_labels[row], text);
            lv_obj_clear_flag(ble_device_labels[row], LV_OBJ_FLAG_HIDDEN);
        } else if (row == 0 && ble_device_count == 0) {
            set_label_text_if_changed(ble_device_labels[row], "Aucun");
            lv_obj_clear_flag(ble_device_labels[row], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(ble_device_labels[row], LV_OBJ_FLAG_HIDDEN);
        }
    }
    lv_obj_set_flag(lists_page, LV_OBJ_FLAG_HIDDEN, active_page != PAGE_LISTS);
    lv_obj_set_flag(graphs_page, LV_OBJ_FLAG_HIDDEN, active_page != PAGE_GRAPHS);
}

static void record_wifi_sample(const wifi_ap_record_t* records, uint16_t count, bool scan_failed) {
    if (!lvgl_port_lock(0)) {
        ESP_LOGW(TAG, "Unable to update Wi-Fi scan results");
        return;
    }
    wifi_ap_count = count;
    wifi_scan_failed = scan_failed;
    if (count > 0) {
        memcpy(wifi_ap_records, records, count * sizeof(wifi_ap_records[0]));
    }
    unsigned int weight = 0;
    for (uint16_t i = 0; i < count; ++i) {
        weight += signal_weight(records[i].rssi);
    }
    wifi_signal_score = weight * 100 / (MAX_AP_RECORDS * 70);
    lv_bar_set_value(wifi_graph_gauge, wifi_signal_score, LV_ANIM_OFF);
    lv_chart_set_next_value(wifi_chart, wifi_chart_series, wifi_signal_score);
    update_display_locked();
    lvgl_port_unlock();
}

static void record_ble_sample(void) {
    if (ble_chart_series && lvgl_port_lock(0)) {
        portENTER_CRITICAL(&ble_scan_lock);
        ble_device_count = ble_scan_count;
        memcpy(ble_devices, ble_scan_devices, ble_device_count * sizeof(ble_devices[0]));
        portEXIT_CRITICAL(&ble_scan_lock);
        unsigned int named_count = 0;
        unsigned int weight = 0;
        for (uint16_t i = 0; i < ble_device_count; ++i) {
            if (ble_devices[i].name[0]) {
                named_count++;
            }
            if (ble_devices[i].rssi != 127) {
                weight += signal_weight(ble_devices[i].rssi);
            }
        }
        unsigned int device_count = ble_device_count;
        ble_signal_score = weight * 100 / (MAX_BLE_DEVICES * 70);
        lv_bar_set_value(ble_graph_gauge, ble_signal_score, LV_ANIM_OFF);
        lv_chart_set_next_value(ble_chart, ble_chart_series, ble_signal_score);
        update_display_locked();
        lvgl_port_unlock();
        ESP_LOGI(TAG, "BLE scan completed: %u device(s), %u named", device_count, named_count);
    } else {
        ESP_LOGW(TAG, "Unable to update BLE scan results");
    }
}

static void button_task(void* parameter) {
    int last_reading = 1;
    int stable_reading = 1;
    int stable_ticks = 0;

    for (;;) {
        int reading = gpio_get_level(BUTTON_PIN);
        if (reading == last_reading) {
            if (stable_ticks < 3) {
                stable_ticks++;
            }
        } else {
            stable_ticks = 0;
            last_reading = reading;
        }

        if (stable_ticks >= 3 && reading != stable_reading) {
            stable_reading = reading;
            if (stable_reading == 0) {
                if (lvgl_port_lock(0)) {
                    if (active_page == PAGE_LISTS) {
                        if (list_page + 1 < list_page_count()) {
                            list_page++;
                        } else {
                            active_page = PAGE_GRAPHS;
                        }
                    } else if (active_page == PAGE_GRAPHS) {
                        active_page = PAGE_WEATHER;
                        weather_show(WEATHER_CURRENT);
                    } else if (active_page == PAGE_WEATHER) {
                        active_page = PAGE_FORECAST;
                        weather_show(WEATHER_FORECAST);
                    } else if (active_page == PAGE_FORECAST) {
                        active_page = PAGE_SATELLITE;
                        weather_show(WEATHER_SATELLITE);
                    } else if (active_page == PAGE_SATELLITE) {
                        active_page = PAGE_RADIO;
                        weather_show(WEATHER_HIDDEN);
                        radio_show(true);
                    } else {
                        active_page = PAGE_LISTS;
                        list_page = 0;
                        radio_show(false);
                    }
                    portENTER_CRITICAL(&ble_scan_lock);
                    radio_page_active = active_page == PAGE_RADIO;
                    wifi_weather_requested =
                        active_page == PAGE_WEATHER || active_page == PAGE_FORECAST ||
                        active_page == PAGE_SATELLITE || active_page == PAGE_RADIO;
                    portEXIT_CRITICAL(&ble_scan_lock);
                    update_display_locked();
                    lvgl_port_unlock();
                } else {
                    ESP_LOGW(TAG, "Unable to update screen after button press");
                }
                if (audio_device != NULL && xSemaphoreTake(audio_mutex, 0) == pdTRUE) {
                    for (size_t i = 0; i < sizeof(button_samples) / sizeof(button_samples[0]);
                         ++i) {
                        const size_t count = sizeof(button_samples) / sizeof(button_samples[0]);
                        const size_t fade_samples = AUDIO_SAMPLE_RATE / 200;
                        size_t fade = i < fade_samples ? i : count - 1 - i;
                        if (fade > fade_samples) {
                            fade = fade_samples;
                        }
                        int amplitude = (int)(6000 * fade / fade_samples);
                        size_t half_period = i < count / 2 ? 15 : 10;
                        button_samples[i] = ((i / half_period) % 2 == 0) ? amplitude : -amplitude;
                    }
                    esp_err_t err =
                        esp_codec_dev_write(audio_device, button_samples, sizeof(button_samples));
                    if (err != ESP_CODEC_DEV_OK) {
                        ESP_LOGW(TAG, "Button sound failed: %s", esp_err_to_name(err));
                    }
                    xSemaphoreGive(audio_mutex);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static lv_obj_t* create_signal_chart(lv_obj_t* parent, uint32_t color, lv_chart_series_t** series) {
    lv_obj_t* chart = lv_chart_create(parent);
    lv_obj_set_size(chart, LCD_H_RES / 2 - 16, 150);
    lv_obj_align(chart, LV_ALIGN_TOP_MID, 0, 78);
    lv_chart_set_type(chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(chart, GRAPH_POINTS);
    lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_Y, 0, 100);
    lv_chart_set_update_mode(chart, LV_CHART_UPDATE_MODE_SHIFT);
    lv_obj_set_style_bg_color(chart, lv_color_hex(0x101F30), LV_PART_MAIN);
    lv_obj_set_style_border_color(chart, lv_color_hex(0x29465C), LV_PART_MAIN);
    lv_obj_set_style_border_width(chart, 1, LV_PART_MAIN);
    lv_obj_set_style_line_color(chart, lv_color_hex(0x29465C), LV_PART_MAIN);
    lv_obj_set_style_line_width(chart, 2, LV_PART_ITEMS);
    lv_obj_set_style_size(chart, 0, 0, LV_PART_INDICATOR);
    *series = lv_chart_add_series(chart, lv_color_hex(color), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_all_value(chart, *series, 0);
    return chart;
}

static lv_obj_t* create_signal_gauge(lv_obj_t* parent, uint32_t color) {
    lv_obj_t* gauge = lv_bar_create(parent);
    lv_obj_set_size(gauge, LCD_H_RES / 2 - 16, 8);
    lv_obj_align(gauge, LV_ALIGN_TOP_MID, 0, 62);
    lv_bar_set_range(gauge, 0, 100);
    lv_bar_set_value(gauge, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(gauge, lv_color_hex(0x193247), LV_PART_MAIN);
    lv_obj_set_style_bg_color(gauge, lv_color_hex(color), LV_PART_INDICATOR);
    lv_obj_set_style_radius(gauge, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_radius(gauge, LV_RADIUS_CIRCLE, LV_PART_INDICATOR);
    return gauge;
}

static lv_obj_t* create_column(lv_obj_t* parent, int x, uint32_t background,
                               uint32_t header_color) {
    lv_obj_t* column = lv_obj_create(parent);
    lv_obj_remove_style_all(column);
    lv_obj_set_size(column, LCD_H_RES / 2 - 2, LCD_V_RES - 2);
    lv_obj_set_style_bg_color(column, lv_color_hex(background), 0);
    lv_obj_set_style_bg_opa(column, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(column, 6, 0);
    lv_obj_align(column, LV_ALIGN_TOP_LEFT, x, 0);
    lv_obj_t* header = lv_obj_create(column);
    lv_obj_remove_style_all(header);
    lv_obj_set_size(header, LCD_H_RES / 2 - 2, 20);
    lv_obj_set_style_bg_color(header, lv_color_hex(header_color), 0);
    lv_obj_set_style_bg_opa(header, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(header, 6, 0);
    lv_obj_remove_flag(header, LV_OBJ_FLAG_CLICKABLE);
    return column;
}

static void create_ui(lv_display_t* display) {
    if (!lvgl_port_lock(0)) {
        ESP_LOGE(TAG, "Unable to lock LVGL");
        return;
    }

    lv_obj_t* screen = lv_display_get_screen_active(display);
    lv_obj_set_style_bg_color(screen, lv_color_hex(0x080F20), 0);

    weather_create(screen);
    radio_create(screen);
    lists_page = lv_obj_create(screen);
    graphs_page = lv_obj_create(screen);
    lv_obj_remove_style_all(lists_page);
    lv_obj_remove_style_all(graphs_page);
    lv_obj_set_size(lists_page, LCD_H_RES, LCD_V_RES);
    lv_obj_set_size(graphs_page, LCD_H_RES, LCD_V_RES);
    lv_obj_align(lists_page, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_align(graphs_page, LV_ALIGN_TOP_MID, 0, 0);

    lv_obj_t* wifi_page = create_column(lists_page, 0, 0x102A3A, 0x174A60);
    lv_obj_t* ble_devices_page = create_column(lists_page, LCD_H_RES / 2, 0x24213A, 0x443365);
    lv_obj_t* wifi_graph_page = create_column(graphs_page, 0, 0x102A3A, 0x174A60);
    lv_obj_t* ble_page = create_column(graphs_page, LCD_H_RES / 2, 0x24213A, 0x443365);

    lv_obj_t* wifi_heading = lv_label_create(wifi_page);
    lv_label_set_text(wifi_heading, "WI-FI");
    lv_obj_set_style_text_color(wifi_heading, lv_color_hex(0x42D9FF), 0);
    lv_obj_set_style_text_font(wifi_heading, &lv_font_montserrat_12, 0);
    lv_obj_align(wifi_heading, LV_ALIGN_TOP_MID, 0, 4);

    wifi_status_label = lv_label_create(wifi_page);
    lv_obj_set_style_text_color(wifi_status_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(wifi_status_label, &lv_font_montserrat_12, 0);
    lv_obj_align(wifi_status_label, LV_ALIGN_TOP_LEFT, 10, 22);

    for (uint16_t row = 0; row < WIFI_ROWS_PER_PAGE; ++row) {
        wifi_row_labels[row] = lv_label_create(wifi_page);
        lv_obj_set_size(wifi_row_labels[row], 76, lv_font_montserrat_12.line_height);
        lv_label_set_long_mode(wifi_row_labels[row], LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_color(wifi_row_labels[row], lv_color_hex(0xDDE7EE), 0);
        lv_obj_set_style_text_font(wifi_row_labels[row], &lv_font_montserrat_12, 0);
        lv_obj_align(wifi_row_labels[row], LV_ALIGN_TOP_LEFT, 4, 43 + row * 19);

        wifi_rssi_labels[row] = lv_label_create(wifi_page);
        lv_obj_set_style_text_color(wifi_rssi_labels[row], lv_color_hex(0xDDE7EE), 0);
        lv_obj_set_style_text_font(wifi_rssi_labels[row], &lv_font_montserrat_12, 0);
        lv_obj_align(wifi_rssi_labels[row], LV_ALIGN_TOP_LEFT, 82, 43 + row * 19);

        wifi_signal_bars[row] = lv_bar_create(wifi_page);
        lv_obj_set_size(wifi_signal_bars[row], 32, 9);
        lv_bar_set_range(wifi_signal_bars[row], -100, -30);
        lv_obj_set_style_bg_color(wifi_signal_bars[row], lv_color_hex(0x193247), LV_PART_MAIN);
        lv_obj_set_style_bg_color(wifi_signal_bars[row], lv_color_hex(0x42D9FF), LV_PART_INDICATOR);
        lv_obj_align(wifi_signal_bars[row], LV_ALIGN_TOP_LEFT, 123, 46 + row * 19);
    }

    lv_obj_t* wifi_graph_heading = lv_label_create(wifi_graph_page);
    lv_label_set_text(wifi_graph_heading, "WI-FI");
    lv_obj_set_style_text_color(wifi_graph_heading, lv_color_hex(0x42D9FF), 0);
    lv_obj_set_style_text_font(wifi_graph_heading, &lv_font_montserrat_12, 0);
    lv_obj_align(wifi_graph_heading, LV_ALIGN_TOP_MID, 0, 4);

    wifi_graph_status_label = lv_label_create(wifi_graph_page);
    lv_obj_set_style_text_color(wifi_graph_status_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(wifi_graph_status_label, &lv_font_montserrat_12, 0);
    lv_obj_align(wifi_graph_status_label, LV_ALIGN_TOP_LEFT, 8, 22);

    wifi_graph_signal_label = lv_label_create(wifi_graph_page);
    lv_obj_set_size(wifi_graph_signal_label, LCD_H_RES / 2 - 16, lv_font_montserrat_12.line_height);
    lv_label_set_long_mode(wifi_graph_signal_label, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_color(wifi_graph_signal_label, lv_color_hex(0xDDE7EE), 0);
    lv_obj_set_style_text_font(wifi_graph_signal_label, &lv_font_montserrat_12, 0);
    lv_obj_align(wifi_graph_signal_label, LV_ALIGN_TOP_LEFT, 8, 42);
    wifi_graph_gauge = create_signal_gauge(wifi_graph_page, 0x42D9FF);
    wifi_chart = create_signal_chart(wifi_graph_page, 0x42D9FF, &wifi_chart_series);

    lv_obj_t* ble_heading = lv_label_create(ble_page);
    lv_label_set_text(ble_heading, "BLUETOOTH");
    lv_obj_set_style_text_color(ble_heading, lv_color_hex(0xE2B8FF), 0);
    lv_obj_set_style_text_font(ble_heading, &lv_font_montserrat_12, 0);
    lv_obj_align(ble_heading, LV_ALIGN_TOP_MID, 0, 4);

    ble_status_label = lv_label_create(ble_page);
    lv_obj_set_style_text_color(ble_status_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(ble_status_label, &lv_font_montserrat_12, 0);
    lv_obj_set_size(ble_status_label, LCD_H_RES / 2 - 16, lv_font_montserrat_12.line_height);
    lv_label_set_long_mode(ble_status_label, LV_LABEL_LONG_DOT);
    lv_obj_align(ble_status_label, LV_ALIGN_TOP_LEFT, 8, 22);

    ble_signal_label = lv_label_create(ble_page);
    lv_obj_set_style_text_color(ble_signal_label, lv_color_hex(0xDDE7EE), 0);
    lv_obj_set_style_text_font(ble_signal_label, &lv_font_montserrat_12, 0);
    lv_obj_align(ble_signal_label, LV_ALIGN_TOP_LEFT, 8, 42);

    ble_graph_gauge = create_signal_gauge(ble_page, 0xD19CFF);
    ble_chart = create_signal_chart(ble_page, 0xD19CFF, &ble_chart_series);

    lv_obj_t* ble_devices_heading = lv_label_create(ble_devices_page);
    lv_label_set_text(ble_devices_heading, "BLUETOOTH");
    lv_obj_set_style_text_color(ble_devices_heading, lv_color_hex(0xE2B8FF), 0);
    lv_obj_set_style_text_font(ble_devices_heading, &lv_font_montserrat_12, 0);
    lv_obj_align(ble_devices_heading, LV_ALIGN_TOP_MID, 0, 4);

    ble_devices_status_label = lv_label_create(ble_devices_page);
    lv_obj_set_style_text_color(ble_devices_status_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(ble_devices_status_label, &lv_font_montserrat_12, 0);
    lv_obj_align(ble_devices_status_label, LV_ALIGN_TOP_LEFT, 10, 22);

    for (uint16_t row = 0; row < BLE_ROWS_PER_PAGE; ++row) {
        ble_device_labels[row] = lv_label_create(ble_devices_page);
        lv_obj_set_size(ble_device_labels[row], LCD_H_RES / 2 - 16,
                        lv_font_montserrat_12.line_height);
        lv_label_set_long_mode(ble_device_labels[row], LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_color(ble_device_labels[row], lv_color_hex(0xDDE7EE), 0);
        lv_obj_set_style_text_font(ble_device_labels[row], &lv_font_montserrat_12, 0);
        lv_obj_align(ble_device_labels[row], LV_ALIGN_TOP_LEFT, 8, 43 + row * 19);
    }

    lv_obj_add_flag(graphs_page, LV_OBJ_FLAG_HIDDEN);
    lvgl_port_unlock();
    update_display();
}

static void init_display(void) {
    gpio_config_t backlight = {
        .pin_bit_mask = 1ULL << LCD_BACKLIGHT_PIN,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&backlight));
    ESP_ERROR_CHECK(gpio_set_level(LCD_BACKLIGHT_PIN, 1));

    spi_bus_config_t bus_config = {
        .mosi_io_num = LCD_MOSI_PIN,
        .sclk_io_num = LCD_CLK_PIN,
        .miso_io_num = GPIO_NUM_NC,
        .quadwp_io_num = GPIO_NUM_NC,
        .quadhd_io_num = GPIO_NUM_NC,
        .max_transfer_sz = LCD_H_RES * 40 * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus_config, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io_handle;
    esp_lcd_panel_io_spi_config_t io_config = {
        .cs_gpio_num = LCD_CS_PIN,
        .dc_gpio_num = LCD_DC_PIN,
        .spi_mode = 0,
        .pclk_hz = 40 * 1000 * 1000,
        .trans_queue_depth = 10,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(LCD_HOST, &io_config, &io_handle));

    const ili9341_vendor_config_t vendor_config = {
        .init_cmds = lcd_init_cmds,
        .init_cmds_size = sizeof(lcd_init_cmds) / sizeof(lcd_init_cmds[0]),
    };
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = GPIO_NUM_NC,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = (void*)&vendor_config,
    };
    esp_lcd_panel_handle_t panel_handle;
    ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(io_handle, &panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true));
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel_handle, true));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, false, true));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    const lvgl_port_cfg_t lvgl_config = ESP_LVGL_PORT_INIT_CONFIG();
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_config));
    const lvgl_port_display_cfg_t display_config = {
        .io_handle = io_handle,
        .panel_handle = panel_handle,
        .buffer_size = LCD_H_RES * 20,
        .double_buffer = false,
        .hres = LCD_H_RES,
        .vres = LCD_V_RES,
        .monochrome = false,
        .color_format = LV_COLOR_FORMAT_RGB565,
        .rotation =
            {
                .swap_xy = true,
                .mirror_x = false,
                .mirror_y = true,
            },
        .flags =
            {
                .buff_dma = true,
                .buff_spiram = false,
                .swap_bytes = true,
            },
    };
    lv_display_t* display = lvgl_port_add_disp(&display_config);
    if (!display) {
        ESP_ERROR_CHECK(ESP_FAIL);
    }
    create_ui(display);
}

static void status_task(void* parameter) {
    for (;;) {
        uint16_t count = MAX_AP_RECORDS;
        bool scan_failed = false;
        portENTER_CRITICAL(&ble_scan_lock);
        bool can_scan = !wifi_connecting && !wifi_disconnecting && !radio_page_active;
        if (can_scan) {
            wifi_scan_running = true;
        }
        portEXIT_CRITICAL(&ble_scan_lock);
        if (!can_scan) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        esp_err_t err = esp_wifi_scan_start(NULL, true);
        portENTER_CRITICAL(&ble_scan_lock);
        wifi_scan_running = false;
        portEXIT_CRITICAL(&ble_scan_lock);
        if (err == ESP_OK) {
            err = esp_wifi_scan_get_ap_records(&count, wifi_scan_records);
            if (err == ESP_OK) {
                for (uint16_t index = 1; index < count; ++index) {
                    wifi_ap_record_t record = wifi_scan_records[index];
                    uint16_t position = index;
                    while (position > 0 && wifi_scan_records[position - 1].rssi < record.rssi) {
                        wifi_scan_records[position] = wifi_scan_records[position - 1];
                        position--;
                    }
                    wifi_scan_records[position] = record;
                }
                ESP_LOGI(TAG, "Wi-Fi scan completed: %u network(s)", (unsigned int)count);
            } else {
                scan_failed = true;
                count = 0;
                ESP_LOGW(TAG, "Wi-Fi scan results failed: %s", esp_err_to_name(err));
            }
        } else {
            if (err == ESP_ERR_WIFI_STATE) {
                ESP_LOGW(TAG, "Wi-Fi scan postponed while connecting");
                vTaskDelay(pdMS_TO_TICKS(10000));
                continue;
            }
            ESP_LOGW(TAG, "Wi-Fi scan failed: %s", esp_err_to_name(err));
            scan_failed = true;
            count = 0;
        }
        record_wifi_sample(wifi_scan_records, count, scan_failed);
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

static esp_err_t init_audio(void) {
    gpio_config_t pa_config = {
        .pin_bit_mask = 1ULL << AUDIO_PA_ENABLE_PIN,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&pa_config), TAG, "PA GPIO setup failed");
    ESP_RETURN_ON_ERROR(gpio_set_level(AUDIO_PA_ENABLE_PIN, 0), TAG,
                        "Speaker amplifier enable failed");

    i2c_master_bus_config_t i2c_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = AUDIO_I2C_SDA_PIN,
        .scl_io_num = AUDIO_I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0,
        .flags = {.enable_internal_pullup = 1},
    };
    i2c_master_bus_handle_t i2c_bus;
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&i2c_config, &i2c_bus), TAG, "Audio I2C setup failed");

    i2s_chan_config_t channel_config = {
        .id = I2S_NUM_0,
        .role = I2S_ROLE_MASTER,
        .dma_desc_num = 6,
        .dma_frame_num = 240,
        .auto_clear_after_cb = true,
        .auto_clear_before_cb = false,
        .intr_priority = 0,
    };
    i2s_chan_handle_t tx_handle;
    i2s_chan_handle_t rx_handle;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&channel_config, &tx_handle, &rx_handle), TAG,
                        "Audio I2S channels setup failed");

    i2s_std_config_t std_config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
        .slot_cfg =
            I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg =
            {
                .mclk = AUDIO_I2S_MCLK_PIN,
                .bclk = AUDIO_I2S_BCLK_PIN,
                .ws = AUDIO_I2S_WS_PIN,
                .dout = AUDIO_I2S_DOUT_PIN,
                .din = AUDIO_I2S_DIN_PIN,
                .invert_flags =
                    {
                        .mclk_inv = false,
                        .bclk_inv = false,
                        .ws_inv = false,
                    },
            },
    };
    std_config.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(tx_handle, &std_config), TAG,
                        "Audio TX format setup failed");
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(rx_handle, &std_config), TAG,
                        "Audio RX format setup failed");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(tx_handle), TAG, "Audio TX channel enable failed");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(rx_handle), TAG, "Audio RX channel enable failed");

    audio_codec_i2s_cfg_t data_config = {
        .port = I2S_NUM_0,
        .rx_handle = rx_handle,
        .tx_handle = tx_handle,
    };
    const audio_codec_data_if_t* data_if = audio_codec_new_i2s_data(&data_config);
    if (data_if == NULL) {
        ESP_LOGE(TAG, "Audio I2S data interface creation failed");
        return ESP_FAIL;
    }

    audio_codec_i2c_cfg_t control_config = {
        .port = I2C_NUM_0,
        .addr = ES8311_CODEC_DEFAULT_ADDR,
        .bus_handle = i2c_bus,
    };
    const audio_codec_ctrl_if_t* control_if = audio_codec_new_i2c_ctrl(&control_config);
    const audio_codec_gpio_if_t* gpio_if = audio_codec_new_gpio();
    if (control_if == NULL || gpio_if == NULL) {
        ESP_LOGE(TAG, "Audio codec control interface creation failed");
        return ESP_FAIL;
    }

    es8311_codec_cfg_t codec_config = {
        .ctrl_if = control_if,
        .gpio_if = gpio_if,
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH,
        .pa_pin = GPIO_NUM_NC,
        .use_mclk = true,
        .hw_gain =
            {
                .pa_voltage = 5.0,
                .codec_dac_voltage = 3.3,
            },
    };
    const audio_codec_if_t* codec_if = es8311_codec_new(&codec_config);
    if (codec_if == NULL) {
        ESP_LOGE(TAG, "ES8311 codec initialization failed");
        return ESP_FAIL;
    }

    esp_codec_dev_cfg_t device_config = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN_OUT,
        .codec_if = codec_if,
        .data_if = data_if,
    };
    audio_device = esp_codec_dev_new(&device_config);
    if (audio_device == NULL) {
        ESP_LOGE(TAG, "Audio device creation failed");
        return ESP_FAIL;
    }

    esp_codec_dev_sample_info_t sample_info = {
        .bits_per_sample = 16,
        .channel = 1,
        .channel_mask = 0,
        .sample_rate = AUDIO_SAMPLE_RATE,
        .mclk_multiple = 0,
    };
    esp_err_t err = esp_codec_dev_open(audio_device, &sample_info);
    if (err != ESP_CODEC_DEV_OK) {
        audio_device = NULL;
        ESP_LOGE(TAG, "Audio device open failed: %s", esp_err_to_name(err));
        return err;
    }
    err = esp_codec_dev_set_out_vol(audio_device, 30);
    if (err != ESP_CODEC_DEV_OK) {
        audio_device = NULL;
        ESP_LOGE(TAG, "Audio volume setup failed: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "ES8311 speaker ready");
    return ESP_OK;
}

static void init_button(void) {
    const gpio_config_t button_config = {
        .pin_bit_mask = 1ULL << BUTTON_PIN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&button_config));
}

void app_main(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    init_display();
    init_wifi();
    weather_start();
    init_bluetooth();
    init_button();
    audio_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(audio_mutex ? ESP_OK : ESP_ERR_NO_MEM);
    err = init_audio();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Button sounds unavailable: %s", esp_err_to_name(err));
    }
    radio_start(audio_device, audio_mutex);
    xTaskCreate(status_task, "connection_status", 6144, NULL, 5, NULL);
    ESP_ERROR_CHECK(xTaskCreate(wifi_connect_task, "wifi_connect", 3072, NULL, 5, NULL) == pdPASS
                        ? ESP_OK
                        : ESP_ERR_NO_MEM);
    xTaskCreate(ble_scan_task, "ble_scan", 4096, NULL, 5, NULL);
    xTaskCreate(button_task, "button", 3072, NULL, 5, NULL);
}
