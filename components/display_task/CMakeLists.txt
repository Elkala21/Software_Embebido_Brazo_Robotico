idf_component_register(SRCS "src/display_task.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES control_task
                                     bsp)
