idf_component_register(
    SRCS "main.c" "power_policy.c"
    INCLUDE_DIRS "."
    REQUIRES app_update board voice_ble audio_pipeline recording button esp_driver_gpio esp_pm esp_timer cjson nvs_flash
)
