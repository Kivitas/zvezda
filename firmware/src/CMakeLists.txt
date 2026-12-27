FILE(GLOB app_sources ${CMAKE_CURRENT_SOURCE_DIR}/*.c)
idf_component_register(SRCS ${app_sources} INCLUDE_DIRS "."
    PRIV_REQUIRES driver esp_driver_gpio esp_driver_ledc esp_driver_i2c esp_timer
                  esp_wifi esp_netif esp_event nvs_flash mqtt esp_system)
