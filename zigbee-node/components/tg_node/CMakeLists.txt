idf_component_register(SRCS "src/tg_node.c"
    INCLUDE_DIRS "include"
    REQUIRES esp-zigbee-lib nvs_flash esp_timer freertos)
