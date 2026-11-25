idf_component_register(
    SRCS "csi2pcd_proto.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_wifi esp_timer esp_netif esp_event nvs_flash
)
