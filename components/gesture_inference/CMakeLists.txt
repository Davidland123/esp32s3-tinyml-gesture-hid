idf_component_register(
    SRCS "gesture_inference.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sensors edge_impulse esp_timer ble_ctrl freertos power_mgr
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wno-unused-variable
    -Wno-missing-field-initializers
    -Wno-error=format
    -Wno-error=unused-but-set-parameter
    -Wno-error=uninitialized
    -Wno-error=maybe-uninitialized
)
