idf_component_register(
    SRCS "power_manager.c"
    INCLUDE_DIRS "include"
    REQUIRES board_support esp_timer esp_hw_support driver
)
