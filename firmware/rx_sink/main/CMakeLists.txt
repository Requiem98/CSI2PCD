idf_component_register(
    SRCS "app_main.c"
    INCLUDE_DIRS "."
    REQUIRES csi2pcd_proto esp_csi_gain_ctrl esp_wifi esp_timer esp_ringbuf esp_driver_uart esp_driver_usb_serial_jtag nvs_flash
)
