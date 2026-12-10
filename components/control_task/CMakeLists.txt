idf_component_register(SRCS "src/control_task.c"
                       INCLUDE_DIRS "include"
                       REQUIRES bsp
                       PRIV_REQUIRES radio_task
                                     storage_task
                                     joint
                                     rc_input
                                     sequence
                                     sequence_store
                                     switch_gesture)
