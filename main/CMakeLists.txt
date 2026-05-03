idf_component_register(SRCS "anemometer_main.c"
                        INCLUDE_DIRS ""
                        REQUIRES esp_driver_gpio esp_driver_uart nvs_flash esp_ringbuf)
