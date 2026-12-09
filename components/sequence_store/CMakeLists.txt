idf_component_register(SRCS "src/sequence_store.c"
                       INCLUDE_DIRS "include"
                       REQUIRES sequence
                       PRIV_REQUIRES nvs_flash)
