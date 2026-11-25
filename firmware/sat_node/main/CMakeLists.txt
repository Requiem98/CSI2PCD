idf_component_register(
    SRCS "app_main.c"
    INCLUDE_DIRS "."
    REQUIRES csi2pcd_proto esp_wifi esp_timer nvs_flash
)

target_compile_definitions(${COMPONENT_LIB} PRIVATE CSI2PCD_SAT_ID=${SAT_ID})
