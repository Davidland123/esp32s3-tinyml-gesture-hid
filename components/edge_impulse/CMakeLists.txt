file(GLOB_RECURSE EDGE_IMPULSE_SOURCES
    "edge-impulse-sdk/classifier/*.cpp"
    "edge-impulse-sdk/dsp/*.cpp"
    "edge-impulse-sdk/tensorflow/lite/core/api/*.cc"
    "edge-impulse-sdk/tensorflow/lite/kernels/*.cc"
    "edge-impulse-sdk/tensorflow/lite/kernels/internal/*.cc"
    "edge-impulse-sdk/tensorflow/lite/kernels/internal/reference/*.cc"
    "edge-impulse-sdk/tensorflow/lite/micro/*.cc"
    "edge-impulse-sdk/tensorflow/lite/micro/kernels/*.cc"
    "edge-impulse-sdk/tensorflow/lite/micro/memory_planner/*.cc"
    "edge-impulse-sdk/porting/espressif/*.cpp"
    "edge-impulse-sdk/porting/espressif/ESP-NN/src/*.c"
    "edge-impulse-sdk/porting/espressif/ESP-NN/src/*/*.c"
    "edge-impulse-sdk/porting/espressif/ESP-NN/src/*/*.S"
    "tflite-model/*.cpp"
)

file(COPY "${CMAKE_CURRENT_LIST_DIR}/tflite-model" DESTINATION "${CMAKE_BINARY_DIR}")

list(FILTER EDGE_IMPULSE_SOURCES EXCLUDE REGEX ".*/test_.*\\.(cc|cpp)$")
list(FILTER EDGE_IMPULSE_SOURCES EXCLUDE REGEX ".*/.*_test\\.(cc|cpp)$")
list(FILTER EDGE_IMPULSE_SOURCES EXCLUDE REGEX ".*/mock_.*\\.(cc|cpp)$")
list(FILTER EDGE_IMPULSE_SOURCES EXCLUDE REGEX ".*/test_helpers\\.(cc|cpp)$")
list(FILTER EDGE_IMPULSE_SOURCES EXCLUDE REGEX ".*/test_helper_custom_ops\\.(cc|cpp)$")
list(FILTER EDGE_IMPULSE_SOURCES EXCLUDE REGEX ".*/recording_.*\\.(cc|cpp)$")
list(FILTER EDGE_IMPULSE_SOURCES EXCLUDE REGEX ".*/fake_micro_context\\.(cc|cpp)$")
list(FILTER EDGE_IMPULSE_SOURCES EXCLUDE REGEX ".*/porting/espressif/esp-dsp/.*")

idf_component_register(
    SRCS ${EDGE_IMPULSE_SOURCES}
    INCLUDE_DIRS
        "."
        "edge-impulse-sdk"
        "edge-impulse-sdk/third_party/flatbuffers/include"
        "edge-impulse-sdk/third_party/gemmlowp"
        "edge-impulse-sdk/third_party/ruy"
        "edge-impulse-sdk/porting/espressif"
        "edge-impulse-sdk/porting/espressif/ESP-NN/include"
        "edge-impulse-sdk/porting/espressif/esp-dsp/modules/common/include"
        "edge-impulse-sdk/porting/espressif/esp-dsp/modules/fft/include"
    REQUIRES esp_timer
)

target_compile_definitions(${COMPONENT_LIB} PUBLIC
    EI_PORTING_ESPRESSIF=1
    EI_CLASSIFIER_USE_FULL_TFLITE=0
    EI_CLASSIFIER_TFLITE_ENABLE_ESP_NN=1
    EI_CLASSIFIER_TFLITE_ENABLE_ESP_NN_S3=1
    ESP_NN=1
    portTICK_RATE_MS=portTICK_PERIOD_MS
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -std=gnu++17
    -Wno-error
    -Wno-unused-parameter
    -Wno-unused-variable
    -Wno-unused-function
    -Wno-missing-field-initializers
    -Wno-type-limits
    -Wno-sign-compare
    -Wno-maybe-uninitialized
)

target_link_libraries(${COMPONENT_LIB} PRIVATE m)

set_source_files_properties(
    "edge-impulse-sdk/tensorflow/lite/micro/kernels/pack.cc"
    PROPERTIES COMPILE_OPTIONS "-O1"
)
