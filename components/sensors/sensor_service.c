#include "sensor_service.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board_config.h"
#include "board_init.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mpu6050_driver.h"

static const char *TAG = "sensor_service";

#define SENSOR_TASK_STACK_SIZE 6144
#define SENSOR_TASK_PRIORITY   8

typedef struct {
    sensor_service_config_t cfg;
    TaskHandle_t task;
    mpu6050_handle_t imu;
    sensor_imu_frame_t *window;
    uint16_t write_index;
    uint16_t valid_count;
    uint16_t step_count;
    uint32_t sequence;
    bool running;
} sensor_service_ctx_t;

static sensor_service_ctx_t s_ctx;

static uint16_t normalized_sample_rate(uint16_t requested)
{
    return requested == 0 ? 100 : requested;
}

static uint16_t normalized_window_size(uint16_t requested)
{
    return requested == 0 ? 100 : requested;
}

static uint16_t normalized_window_step(uint16_t requested)
{
    return requested == 0 ? 20 : requested;
}

static void print_csv_header(void)
{
    printf("type,seq,timestamp_us,accel_x_raw,accel_y_raw,accel_z_raw,gyro_x_raw,gyro_y_raw,gyro_z_raw,"
           "accel_x_g,accel_y_g,accel_z_g,gyro_x_dps,gyro_y_dps,gyro_z_dps,temp_c,"
           "dmp_valid,qw,qx,qy,qz,roll_deg,pitch_deg,yaw_deg\r\n");
}

static void print_frame_csv(const sensor_imu_frame_t *frame)
{
    printf("imu,%" PRIu32 ",%" PRId64 ",%d,%d,%d,%d,%d,%d,"
           "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.2f,"
           "%u,%.6f,%.6f,%.6f,%.6f,%.3f,%.3f,%.3f\r\n",
           frame->sequence,
           frame->timestamp_us,
           frame->accel_raw[0], frame->accel_raw[1], frame->accel_raw[2],
           frame->gyro_raw[0], frame->gyro_raw[1], frame->gyro_raw[2],
           frame->accel_g[0], frame->accel_g[1], frame->accel_g[2],
           frame->gyro_dps[0], frame->gyro_dps[1], frame->gyro_dps[2],
           frame->temperature_c,
           frame->dmp_valid ? 1U : 0U,
           frame->quat.w, frame->quat.x, frame->quat.y, frame->quat.z,
           frame->euler.roll_deg, frame->euler.pitch_deg, frame->euler.yaw_deg);
}

static void build_ordered_window(sensor_service_ctx_t *ctx, sensor_imu_frame_t *ordered)
{
    const uint16_t n = ctx->cfg.window_size;
    const uint16_t oldest = ctx->write_index % n;
    for (uint16_t i = 0; i < n; ++i) {
        ordered[i] = ctx->window[(oldest + i) % n];
    }
}

static void maybe_emit_window(sensor_service_ctx_t *ctx)
{
    if (ctx->valid_count < ctx->cfg.window_size) {
        return;
    }

    if (ctx->step_count < ctx->cfg.window_step) {
        return;
    }

    ctx->step_count = 0;

    sensor_imu_frame_t *ordered = malloc(sizeof(sensor_imu_frame_t) * ctx->cfg.window_size);
    if (ordered == NULL) {
        ESP_LOGE(TAG, "alloc ordered window failed");
        return;
    }

    build_ordered_window(ctx, ordered);

    const sensor_imu_window_t win = {
        .start_sequence = ordered[0].sequence,
        .end_sequence = ordered[ctx->cfg.window_size - 1].sequence,
        .sample_count = ctx->cfg.window_size,
        .samples = ordered,
    };

    printf("window,%" PRIu32 ",%" PRIu32 ",%u\r\n",
           win.start_sequence, win.end_sequence, win.sample_count);

    if (ctx->cfg.window_callback != NULL) {
        ctx->cfg.window_callback(&win, ctx->cfg.window_user_ctx);
    }

    free(ordered);
}

static esp_err_t sensor_service_init_imu(sensor_service_ctx_t *ctx)
{
    const mpu6050_config_t imu_cfg = {
        .bus = board_i2c_get_bus(),
        .i2c_addr = BOARD_MPU6050_I2C_ADDR,
        .i2c_freq_hz = BOARD_I2C_FREQ_HZ,
    };

    ESP_RETURN_ON_ERROR(mpu6050_create(&imu_cfg, &ctx->imu), TAG, "create mpu6050 failed");
    ESP_RETURN_ON_ERROR(mpu6050_probe(ctx->imu), TAG, "probe mpu6050 failed");
    ESP_RETURN_ON_ERROR(mpu6050_init(ctx->imu, ctx->cfg.sample_rate_hz), TAG, "init mpu6050 failed");

    if (ctx->cfg.auto_calibrate) {
        esp_err_t cal_err = mpu6050_auto_calibrate(ctx->imu, NULL);
        if (cal_err != ESP_OK) {
            ESP_LOGW(TAG, "auto calibration skipped/failed: %s", esp_err_to_name(cal_err));
        }
    }

    if (ctx->cfg.enable_dmp) {
        esp_err_t dmp_err = mpu6050_enable_dmp(ctx->imu);
        if (dmp_err != ESP_OK) {
            ESP_LOGW(TAG, "DMP disabled: %s", esp_err_to_name(dmp_err));
        }
    }

    return ESP_OK;
}

static void sensor_task(void *arg)
{
    sensor_service_ctx_t *ctx = (sensor_service_ctx_t *)arg;
    const TickType_t period_ticks = pdMS_TO_TICKS(1000 / ctx->cfg.sample_rate_hz);
    TickType_t last_wake = xTaskGetTickCount();

    if (ctx->cfg.print_csv) {
        print_csv_header();
    }

    ESP_LOGI(TAG, "sensor_task started sample_rate=%uHz window=%u step=%u serial=%d",
             ctx->cfg.sample_rate_hz, ctx->cfg.window_size, ctx->cfg.window_step, BOARD_SERIAL_BAUD_RATE);

    while (true) {
        sensor_imu_frame_t frame = {0};
        esp_err_t err = mpu6050_read_frame(ctx->imu, &frame);
        if (err == ESP_OK) {
            frame.timestamp_us = esp_timer_get_time();
            frame.sequence = ctx->sequence++;

            ctx->window[ctx->write_index] = frame;
            ctx->write_index = (ctx->write_index + 1) % ctx->cfg.window_size;
            if (ctx->valid_count < ctx->cfg.window_size) {
                ctx->valid_count++;
            }
            ctx->step_count++;

            if (ctx->cfg.print_csv) {
                print_frame_csv(&frame);
            }
            maybe_emit_window(ctx);
        } else {
            ESP_LOGW(TAG, "read imu failed: %s", esp_err_to_name(err));
        }

        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

esp_err_t sensor_service_start(const sensor_service_config_t *config)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "config is NULL");
    ESP_RETURN_ON_FALSE(!s_ctx.running, ESP_ERR_INVALID_STATE, TAG, "sensor service already running");

    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.cfg = *config;
    s_ctx.cfg.sample_rate_hz = normalized_sample_rate(config->sample_rate_hz);
    s_ctx.cfg.window_size = normalized_window_size(config->window_size);
    s_ctx.cfg.window_step = normalized_window_step(config->window_step);

    ESP_RETURN_ON_FALSE(s_ctx.cfg.sample_rate_hz <= 1000, ESP_ERR_INVALID_ARG, TAG, "unsupported sample rate");
    ESP_RETURN_ON_FALSE(s_ctx.cfg.window_size >= s_ctx.cfg.window_step, ESP_ERR_INVALID_ARG, TAG, "window < step");

    s_ctx.window = calloc(s_ctx.cfg.window_size, sizeof(sensor_imu_frame_t));
    ESP_RETURN_ON_FALSE(s_ctx.window != NULL, ESP_ERR_NO_MEM, TAG, "alloc window failed");

    esp_err_t err = sensor_service_init_imu(&s_ctx);
    if (err != ESP_OK) {
        free(s_ctx.window);
        memset(&s_ctx, 0, sizeof(s_ctx));
        return err;
    }

    BaseType_t ok = xTaskCreate(sensor_task, "sensor_task", SENSOR_TASK_STACK_SIZE, &s_ctx,
                                SENSOR_TASK_PRIORITY, &s_ctx.task);
    if (ok != pdPASS) {
        free(s_ctx.window);
        memset(&s_ctx, 0, sizeof(s_ctx));
        return ESP_ERR_NO_MEM;
    }

    s_ctx.running = true;
    return ESP_OK;
}

bool sensor_service_is_running(void)
{
    return s_ctx.running;
}
