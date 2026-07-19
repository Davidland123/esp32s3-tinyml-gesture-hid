idf_component_register(
    SRCS "sensor_service.c" "mpu6050_driver.c"
    INCLUDE_DIRS "include"
    REQUIRES board_support esp_timer freertos driver esp_driver_i2c
)

target_link_libraries(${COMPONENT_LIB} PRIVATE m)
