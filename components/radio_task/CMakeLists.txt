idf_component_register(SRCS "src/radio_task.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES bsp
                                     crsf
                                     rc_input)
