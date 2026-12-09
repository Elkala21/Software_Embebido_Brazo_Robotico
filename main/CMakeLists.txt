idf_component_register(SRCS "main.c"
                            "radio_task.c"
                            "control_task.c"
                            "monitor_task.c"
                            "storage_task.c"
                            "display_task.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES bsp
                                     crsf
                                     joint
                                     rc_input
                                     sequence
                                     sequence_store
                                     switch_gesture
                                     nvs_flash)
