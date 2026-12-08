#include "radio.h"

#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <time.h>

#include "esp_audio_simple_dec.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "esp_mp3_dec.h"
#include "freertos/event_groups.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"

#define TAG "radio"
#define RADIO_VISIBLE BIT0
#define RADIO_ONLINE BIT1
#define RADIO_INPUT_BYTES 2048
#define RADIO_PCM_BYTES 4608
#define RADIO_BUFFER_BYTES 96001
#define RADIO_PREFILL_BYTES 80000
#define BUTTON_SAMPLE_RATE 24000
#define RADIO_VOLUME 75

static const char stream_url[] = "https://radio.ekodesgarrigues.com/eko-des-garrigues-128k.mp3";
static EventGroupHandle_t events;
static lv_obj_t* page;
static lv_obj_t* status_label;
static lv_obj_t* vu_meter;
static esp_codec_dev_handle_t audio_device;
static SemaphoreHandle_t audio_mutex;
static atomic_uint page_generation;

static bool radio_ready(unsigned int generation) {
    const EventBits_t required = RADIO_VISIBLE | RADIO_ONLINE;
    return atomic_load(&page_generation) == generation &&
           (xEventGroupGetBits(events) & required) == required;
}

static void radio_status(const char* text) {
    if (lvgl_port_lock(0)) {
        if (xEventGroupGetBits(events) & RADIO_VISIBLE) {
            lv_label_set_text(status_label, text);
        }
        lvgl_port_unlock();
    } else {
        ESP_LOGW(TAG, "Cannot update radio status");
    }
}

static lv_obj_t* radio_label(int x, int y, const char* text, uint32_t color) {
    lv_obj_t* label = lv_label_create(page);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    lv_obj_align(label, LV_ALIGN_TOP_LEFT, x, y);
    lv_label_set_text(label, text);
    return label;
}

void radio_create(lv_obj_t* screen) {
    events = xEventGroupCreate();
    configASSERT(events != NULL);
    page = lv_obj_create(screen);
    lv_obj_remove_style_all(page);
    lv_obj_set_size(page, 320, 240);
    lv_obj_set_style_bg_color(page, lv_color_hex(0x202440), 0);
    lv_obj_set_style_bg_opa(page, LV_OPA_COVER, 0);
    lv_obj_add_flag(page, LV_OBJ_FLAG_HIDDEN);
    radio_label(18, 18, "RADIO INTERNET", 0xD19CFF);
    radio_label(246, 18, "VOL 75%", 0xD19CFF);
    lv_obj_t* name = radio_label(18, 62, "L'EKO DES", 0xFFE873);
    lv_obj_set_style_text_font(name, &lv_font_montserrat_20, 0);
    name = radio_label(18, 91, "GARRIGUES", 0xFFE873);
    lv_obj_set_style_text_font(name, &lv_font_montserrat_20, 0);
    radio_label(18, 128, "88.5 FM  |  MONTPELLIER", 0x42D9FF);
    status_label = radio_label(18, 173, "En attente du Wi-Fi", 0xDDE7EE);
    lv_obj_set_size(status_label, 284, lv_font_montserrat_12.line_height);
    lv_label_set_long_mode(status_label, LV_LABEL_LONG_DOT);
    radio_label(18, 208, "SON", 0x42D9FF);
    vu_meter = lv_bar_create(page);
    lv_obj_set_size(vu_meter, 226, 12);
    lv_obj_align(vu_meter, LV_ALIGN_TOP_LEFT, 76, 208);
    lv_bar_set_range(vu_meter, 0, 100);
    lv_bar_set_value(vu_meter, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(vu_meter, lv_color_hex(0x39435B), LV_PART_MAIN);
    lv_obj_set_style_bg_color(vu_meter, lv_color_hex(0x56E8A8), LV_PART_INDICATOR);
}

void radio_show(bool visible) {
    lv_obj_set_flag(page, LV_OBJ_FLAG_HIDDEN, !visible);
    if (visible) {
        lv_bar_set_value(vu_meter, 0, LV_ANIM_OFF);
        lv_label_set_text(status_label,
                          audio_device ? "En attente du Wi-Fi" : "Audio indisponible");
        xEventGroupSetBits(events, RADIO_VISIBLE);
    } else {
        atomic_fetch_add(&page_generation, 1);
        xEventGroupClearBits(events, RADIO_VISIBLE);
    }
}

void radio_set_connected(bool connected) {
    if (connected) {
        xEventGroupSetBits(events, RADIO_ONLINE);
    } else {
        xEventGroupClearBits(events, RADIO_ONLINE);
        radio_status("En attente du Wi-Fi");
    }
}

static bool set_audio_format(uint32_t rate) {
    esp_codec_dev_sample_info_t info = {
        .bits_per_sample = 16,
        .channel = 1,
        .sample_rate = rate,
    };
    int err = esp_codec_dev_open(audio_device, &info);
    if (err != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "Audio open failed: %d", err);
        if (esp_codec_dev_close(audio_device) != ESP_CODEC_DEV_OK) {
            ESP_LOGE(TAG, "Cannot close audio device after open failure");
        }
        return false;
    }
    return true;
}

typedef struct {
    esp_http_client_handle_t client;
    StreamBufferHandle_t buffer;
    SemaphoreHandle_t done;
    uint8_t* input;
    unsigned int generation;
    atomic_bool stop;
    atomic_bool failed;
} radio_reader_t;

static void radio_reader_task(void* arg) {
    radio_reader_t* reader = arg;
    while (!atomic_load(&reader->stop) && radio_ready(reader->generation)) {
        int bytes = esp_http_client_read(reader->client, (char*)reader->input, RADIO_INPUT_BYTES);
        if (bytes <= 0) {
            if (!atomic_load(&reader->stop) && radio_ready(reader->generation)) {
                ESP_LOGW(TAG, "Radio stream read failed: %d", bytes);
                atomic_store(&reader->failed, true);
            }
            break;
        }
        size_t sent = 0;
        while (sent < (size_t)bytes && !atomic_load(&reader->stop) &&
               radio_ready(reader->generation)) {
            sent += xStreamBufferSend(reader->buffer, reader->input + sent, bytes - sent,
                                      pdMS_TO_TICKS(100));
        }
    }
    xSemaphoreGive(reader->done);
    vTaskDelete(NULL);
}

static bool radio_prefill(radio_reader_t* reader) {
    TickType_t start = xTaskGetTickCount();
    radio_status("Mise en tampon...");
    while (radio_ready(reader->generation)) {
        if (atomic_load(&reader->failed)) {
            radio_status("Flux interrompu");
            return false;
        }
        if (xStreamBufferBytesAvailable(reader->buffer) >= RADIO_PREFILL_BYTES) {
            ESP_LOGI(TAG, "Radio buffer ready: %u bytes",
                     (unsigned int)xStreamBufferBytesAvailable(reader->buffer));
            return true;
        }
        if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(30000)) {
            ESP_LOGW(TAG, "Radio buffer filling timed out");
            radio_status("Flux trop lent");
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    return false;
}

static void play_stream(unsigned int generation) {
    uint8_t* input = heap_caps_malloc(RADIO_INPUT_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    int16_t* pcm = heap_caps_malloc(RADIO_PCM_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint8_t* reader_input =
        heap_caps_malloc(RADIO_INPUT_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint8_t* buffer_storage =
        heap_caps_malloc(RADIO_BUFFER_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    StaticStreamBuffer_t buffer_control;
    StreamBufferHandle_t buffer = NULL;
    SemaphoreHandle_t reader_done = NULL;
    radio_reader_t reader = {0};
    esp_audio_simple_dec_handle_t decoder = NULL;
    esp_http_client_handle_t client = NULL;
    bool reader_started = false;
    bool audio_locked = false;
    bool audio_changed = false;
    bool radio_audio_open = false;
    bool playing = false;
    int previous_volume = 0;
    uint32_t sample_rate = 0;
    uint32_t fade_samples = 0;
    uint32_t fade_position = 0;
    unsigned int peak = 0;
    TickType_t last_meter_update = xTaskGetTickCount();
    if (!input || !pcm || !reader_input || !buffer_storage) {
        ESP_LOGE(TAG, "Not enough memory for radio buffers");
        radio_status("Memoire insuffisante");
        goto cleanup;
    }
    esp_audio_simple_dec_cfg_t decoder_config = {.dec_type = ESP_AUDIO_SIMPLE_DEC_TYPE_MP3};
    esp_audio_err_t decoder_err = esp_audio_simple_dec_open(&decoder_config, &decoder);
    if (decoder_err != ESP_AUDIO_ERR_OK) {
        ESP_LOGE(TAG, "MP3 decoder open failed: %d", decoder_err);
        radio_status("Decodeur MP3 indisponible");
        goto cleanup;
    }
    esp_http_client_config_t config = {
        .url = stream_url,
        .timeout_ms = 3000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    client = esp_http_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "HTTP client creation failed");
        radio_status("Connexion radio impossible");
        goto cleanup;
    }
    radio_status("Connexion a la radio...");
    esp_err_t err = esp_http_client_open(client, 0);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Radio connection failed: %s", esp_err_to_name(err));
        radio_status("Connexion radio impossible");
        goto cleanup;
    }
    int64_t headers = esp_http_client_fetch_headers(client);
    int status = esp_http_client_get_status_code(client);
    if (headers < 0 || status != 200) {
        ESP_LOGW(TAG, "Radio response failed: headers=%lld HTTP=%d", (long long)headers, status);
        radio_status("Flux radio indisponible");
        goto cleanup;
    }
    buffer = xStreamBufferCreateStatic(RADIO_BUFFER_BYTES, 1, buffer_storage, &buffer_control);
    reader_done = xSemaphoreCreateBinary();
    if (!buffer || !reader_done) {
        ESP_LOGE(TAG, "Cannot create radio buffer synchronization");
        radio_status("Memoire insuffisante");
        goto cleanup;
    }
    reader.client = client;
    reader.buffer = buffer;
    reader.done = reader_done;
    reader.input = reader_input;
    reader.generation = generation;
    atomic_init(&reader.stop, false);
    atomic_init(&reader.failed, false);
    if (xTaskCreate(radio_reader_task, "radio_reader", 8192, &reader, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Cannot start radio network task");
        radio_status("Memoire insuffisante");
        goto cleanup;
    }
    reader_started = true;
    if (!radio_prefill(&reader)) {
        goto cleanup;
    }
    while (radio_ready(generation)) {
        size_t bytes = xStreamBufferReceive(buffer, input, RADIO_INPUT_BYTES, 0);
        if (bytes == 0) {
            if (atomic_load(&reader.failed)) {
                radio_status("Flux interrompu");
                break;
            }
            ESP_LOGW(TAG, "Radio buffer exhausted; refilling");
            playing = false;
            fade_position = 0;
            if (!radio_prefill(&reader)) {
                break;
            }
            continue;
        }
        esp_audio_simple_dec_raw_t raw = {.buffer = input, .len = (uint32_t)bytes};
        while (raw.len && radio_ready(generation)) {
            esp_audio_simple_dec_out_t output = {
                .buffer = (uint8_t*)pcm,
                .len = RADIO_PCM_BYTES,
            };
            decoder_err = esp_audio_simple_dec_process(decoder, &raw, &output);
            if (decoder_err != ESP_AUDIO_ERR_OK || raw.consumed > raw.len ||
                (!raw.consumed && !output.decoded_size)) {
                ESP_LOGW(TAG, "MP3 decode failed: %d, needed %lu", decoder_err,
                         (unsigned long)output.needed_size);
                radio_status("Erreur de lecture MP3");
                goto cleanup;
            }
            raw.buffer += raw.consumed;
            raw.len -= raw.consumed;
            if (!output.decoded_size) {
                continue;
            }
            esp_audio_simple_dec_info_t info = {0};
            decoder_err = esp_audio_simple_dec_get_info(decoder, &info);
            if (decoder_err != ESP_AUDIO_ERR_OK || info.bits_per_sample != 16 ||
                (info.channel != 1 && info.channel != 2) || info.sample_rate == 0 ||
                output.decoded_size % (sizeof(int16_t) * info.channel) != 0) {
                ESP_LOGW(TAG, "Unsupported radio audio format: %d, %lu Hz, %u bits, %u channels",
                         decoder_err, (unsigned long)info.sample_rate, info.bits_per_sample,
                         info.channel);
                radio_status("Format radio incompatible");
                goto cleanup;
            }
            if (sample_rate != info.sample_rate) {
                if (!audio_locked) {
                    if (xSemaphoreTake(audio_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
                        ESP_LOGW(TAG, "Audio device busy");
                        radio_status("Audio occupe");
                        goto cleanup;
                    }
                    audio_locked = true;
                    if (esp_codec_dev_get_out_vol(audio_device, &previous_volume) !=
                        ESP_CODEC_DEV_OK) {
                        ESP_LOGE(TAG, "Cannot read previous audio volume");
                        radio_status("Erreur audio");
                        goto cleanup;
                    }
                }
                if (esp_codec_dev_close(audio_device) != ESP_CODEC_DEV_OK) {
                    ESP_LOGE(TAG, "Audio close failed");
                    radio_status("Erreur audio");
                    goto cleanup;
                }
                audio_changed = true;
                radio_audio_open = false;
                if (!set_audio_format(info.sample_rate)) {
                    radio_status("Format audio indisponible");
                    goto cleanup;
                }
                radio_audio_open = true;
                if (esp_codec_dev_set_out_vol(audio_device, RADIO_VOLUME) != ESP_CODEC_DEV_OK) {
                    ESP_LOGE(TAG, "Cannot set radio volume");
                    radio_status("Erreur volume radio");
                    goto cleanup;
                }
                sample_rate = info.sample_rate;
                fade_samples = sample_rate / 4;
                if (fade_samples == 0) {
                    fade_samples = 1;
                }
                fade_position = 0;
            }
            size_t samples = output.decoded_size / sizeof(int16_t);
            if (info.channel == 2) {
                samples /= 2;
                for (size_t i = 0; i < samples; ++i) {
                    pcm[i] = (int16_t)(((int32_t)pcm[2 * i] + pcm[2 * i + 1]) / 2);
                }
            }
            for (size_t i = 0; i < samples; ++i) {
                int32_t value = pcm[i];
                unsigned int magnitude = value < 0 ? (unsigned int)-value : (unsigned int)value;
                if (magnitude > peak) {
                    peak = magnitude;
                }
                if (fade_position < fade_samples) {
                    pcm[i] = (int16_t)(((int64_t)value * fade_position) / fade_samples);
                    ++fade_position;
                }
            }
            if (!radio_ready(generation)) {
                break;
            }
            if (esp_codec_dev_write(audio_device, pcm, samples * sizeof(int16_t)) !=
                ESP_CODEC_DEV_OK) {
                ESP_LOGE(TAG, "Radio audio write failed");
                radio_status("Erreur audio");
                goto cleanup;
            }
            if (!playing) {
                radio_status("Lecture en direct");
                playing = true;
            }
            TickType_t now = xTaskGetTickCount();
            if (now - last_meter_update >= pdMS_TO_TICKS(150)) {
                if (lvgl_port_lock(0)) {
                    if (radio_ready(generation)) {
                        lv_bar_set_value(vu_meter, (peak * 100U) / 32768U, LV_ANIM_OFF);
                    }
                    lvgl_port_unlock();
                } else {
                    ESP_LOGW(TAG, "Cannot update radio meter");
                }
                peak = 0;
                last_meter_update = now;
            }
        }
    }
cleanup:
    if (reader_started) {
        atomic_store(&reader.stop, true);
    }
    if (lvgl_port_lock(0)) {
        if (radio_ready(generation)) {
            lv_bar_set_value(vu_meter, 0, LV_ANIM_OFF);
        }
        lvgl_port_unlock();
    } else {
        ESP_LOGW(TAG, "Cannot clear radio meter");
    }
    if (audio_changed) {
        if (radio_audio_open && esp_codec_dev_close(audio_device) != ESP_CODEC_DEV_OK) {
            ESP_LOGE(TAG, "Radio audio close failed");
        }
        if (!set_audio_format(BUTTON_SAMPLE_RATE)) {
            ESP_LOGE(TAG, "Unable to restore button sound format");
        } else if (esp_codec_dev_set_out_vol(audio_device, previous_volume) != ESP_CODEC_DEV_OK) {
            ESP_LOGE(TAG, "Unable to restore button sound volume");
        }
    }
    if (audio_locked) {
        xSemaphoreGive(audio_mutex);
    }
    if (reader_started) {
        xSemaphoreTake(reader_done, portMAX_DELAY);
    }
    if (reader_done) {
        vSemaphoreDelete(reader_done);
    }
    if (buffer) {
        vStreamBufferDelete(buffer);
    }
    if (client) {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
    }
    if (decoder) {
        esp_audio_simple_dec_close(decoder);
    }
    free(buffer_storage);
    free(reader_input);
    free(pcm);
    free(input);
}

static void radio_task(void* arg) {
    (void)arg;
    for (;;) {
        xEventGroupWaitBits(events, RADIO_VISIBLE | RADIO_ONLINE, pdFALSE, pdTRUE, portMAX_DELAY);
        if (!audio_device) {
            radio_status("Audio indisponible");
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }
        time_t now;
        time(&now);
        if (now < 1700000000) {
            radio_status("Synchronisation de l'heure");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        play_stream(atomic_load(&page_generation));
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

void radio_start(esp_codec_dev_handle_t device, SemaphoreHandle_t audio_lock) {
    audio_device = device;
    audio_mutex = audio_lock;
    esp_audio_err_t err = esp_mp3_dec_register();
    if (err != ESP_AUDIO_ERR_OK) {
        ESP_LOGE(TAG, "MP3 decoder registration failed: %d", err);
        audio_device = NULL;
        return;
    }
    BaseType_t result = xTaskCreate(radio_task, "radio", 8192, NULL, 5, NULL);
    ESP_ERROR_CHECK(result == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
