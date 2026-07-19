idf_component_register(
    SRCS "app_main.c"
    INCLUDE_DIRS "."
    REQUIRES board_support sensors gesture_inference ble_ctrl power_mgr
)
