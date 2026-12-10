idf_component_register(SRCS "src/storage_task.c"
                       INCLUDE_DIRS "include"
                       REQUIRES sequence
                       PRIV_REQUIRES sequence_store)
