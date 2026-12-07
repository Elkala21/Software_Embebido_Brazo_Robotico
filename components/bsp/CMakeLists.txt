idf_component_register(SRCS "src/bsp.c"
                            "src/servo.c"
                            "src/receiver.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "src"
                       PRIV_REQUIRES esp_driver_gpio
                                     esp_driver_ledc
                                     esp_driver_uart)
