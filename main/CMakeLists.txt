idf_component_register(
    SRCS "main.c" "weather.c" "radio.c"
    INCLUDE_DIRS "."
    REQUIRES
        bt
        driver
        esp_codec_dev
        esp_audio_codec
        esp_driver_i2c
        esp_driver_i2s
        esp_event
        esp_http_client
        esp_lcd
        esp_netif
        esp_rom
        esp_wifi
        cjson
        mbedtls
        nvs_flash
        esp_lcd_ili9341
        esp_lvgl_port
        lvgl
)
