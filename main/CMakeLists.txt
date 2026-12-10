idf_component_register(SRCS "main.c"
                       PRIV_REQUIRES bsp
                                     rc_input
                                     radio_task
                                     storage_task
                                     control_task
                                     monitor_task
                                     display_task
                                     nvs_flash)
