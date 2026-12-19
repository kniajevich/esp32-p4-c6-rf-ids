idf_component_register(
    SRCS "app_main.c"
    INCLUDE_DIRS "." "../../shared"
    REQUIRES esp_driver_sdio esp_wifi bt ieee802154 nvs_flash esp_timer
)
