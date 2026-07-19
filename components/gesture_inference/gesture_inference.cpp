#include "gesture_inference.h"

#include <stddef.h>
#include <inttypes.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "ble_service.h"
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "model-parameters/model_metadata.h"
#include "power_manager.h"

static const char *TAG = "gesture_inference";

#define INFERENCE_TASK_STACK_SIZE 8192
#define INFERENCE_TASK_PRIORITY   7
#define INFERENCE_QUEUE_LENGTH    3

static constexpr float kTrackConfidenceThreshold = 0.92f;
static constexpr float kVolumeConfidenceThreshold = 0.82f;
static constexpr float kPlaybackConfidenceThreshold = 0.88f;
static constexpr float kMuteConfidenceThreshold = 0.90f;
static constexpr float kDangerousConfidenceThreshold = 0.92f;
static constexpr uint8_t kTrackConsecutiveRequired = 2;
static constexpr uint8_t kVolumeConsecutiveRequired = 2;
static constexpr uint8_t kPlaybackConsecutiveRequired = 2;
static constexpr uint8_t kMuteConsecutiveRequired = 3;
static constexpr uint8_t kDangerousConsecutiveRequired = 4;
static constexpr int64_t kTrackFirstTapCooldownUs = 250 * 1000;
static constexpr int64_t kTrackTriggeredCooldownUs = 1500 * 1000;
static constexpr int64_t kVolumeCooldownUs = 600 * 1000;
static constexpr int64_t kPlaybackCooldownUs = 1000 * 1000;
static constexpr int64_t kDangerousCooldownUs = 1500 * 1000;
static constexpr int64_t kGestureSuppressPrintMinUs = 20 * 1000;
static constexpr int64_t kIdleUnlockStableUs = 600 * 1000;
static constexpr int64_t kTrackDoubleTapWindowUs = 3500 * 1000;
static constexpr int64_t kTrackReturnIgnoreUs = 1200 * 1000;
static constexpr uint8_t kMaxVolumeRepeats = 5;

static float s_features[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];
static size_t s_candidate_index = SIZE_MAX;
static uint8_t s_candidate_count = 0;
static int64_t s_cooldown_until_us = 0;
static size_t s_locked_event_index = SIZE_MAX;
static int64_t s_idle_since_us = 0;
static size_t s_volume_repeat_index = SIZE_MAX;
static uint8_t s_volume_repeat_count = 0;
static size_t s_track_pending_index = SIZE_MAX;
static int64_t s_track_pending_until_us = 0;
static int64_t s_track_return_ignore_until_us = 0;
static bool s_track_return_seen = false;
static QueueHandle_t s_window_queue;
static TaskHandle_t s_inference_task;
static bool s_inference_running;

typedef struct {
    uint32_t start_sequence;
    uint32_t end_sequence;
    uint16_t sample_count;
    sensor_imu_frame_t samples[EI_CLASSIFIER_RAW_SAMPLE_COUNT];
} inference_window_msg_t;

static int get_signal_data(size_t offset, size_t length, float *out_ptr)
{
    if ((offset + length) > EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE) {
        return EIDSP_OUT_OF_BOUNDS;
    }

    for (size_t i = 0; i < length; ++i) {
        out_ptr[i] = s_features[offset + i];
    }
    return EIDSP_OK;
}

static void fill_features_from_window(const sensor_imu_window_t *window)
{
    size_t out = 0;
    for (uint16_t i = 0; i < window->sample_count; ++i) {
        const sensor_imu_frame_t *sample = &window->samples[i];
        s_features[out++] = sample->accel_g[0];
        s_features[out++] = sample->accel_g[1];
        s_features[out++] = sample->accel_g[2];
        s_features[out++] = sample->gyro_dps[0];
        s_features[out++] = sample->gyro_dps[1];
        s_features[out++] = sample->gyro_dps[2];
    }
}

static bool is_idle_label(size_t index)
{
    return strcmp(ei_classifier_inferencing_categories[index], "idle") == 0;
}

static bool is_label(const char *label, const char *expected)
{
    return strcmp(label, expected) == 0;
}

static bool is_volume_label(const char *label)
{
    return is_label(label, "up") || is_label(label, "down");
}

static bool is_track_label(const char *label)
{
    return is_label(label, "left") || is_label(label, "right");
}

static const char *gesture_action_for_label(const char *label)
{
    if (strcmp(label, "up") == 0) {
        return "volume_up";
    }
    if (strcmp(label, "down") == 0) {
        return "volume_down";
    }
    if (strcmp(label, "left") == 0) {
        return "previous";
    }
    if (strcmp(label, "right") == 0) {
        return "next";
    }
    if (strcmp(label, "forward") == 0) {
        return "play_pause";
    }
    if (strcmp(label, "backward") == 0) {
        return "stop";
    }
    if (strcmp(label, "clockwise") == 0) {
        return "shuffle_toggle";
    }
    if (strcmp(label, "counterclockwise") == 0) {
        return "mute_toggle";
    }
    return "unknown";
}

static uint8_t consecutive_required_for_label(const char *label)
{
    if (is_volume_label(label)) {
        return kVolumeConsecutiveRequired;
    }
    if (is_track_label(label)) {
        return kTrackConsecutiveRequired;
    }
    if (is_label(label, "forward")) {
        return kPlaybackConsecutiveRequired;
    }
    if (is_label(label, "counterclockwise")) {
        return kMuteConsecutiveRequired;
    }
    if (is_label(label, "backward")) {
        return kDangerousConsecutiveRequired;
    }
    return kTrackConsecutiveRequired;
}

static float confidence_threshold_for_label(const char *label)
{
    if (is_volume_label(label)) {
        return kVolumeConfidenceThreshold;
    }
    if (is_track_label(label)) {
        return kTrackConfidenceThreshold;
    }
    if (is_label(label, "forward")) {
        return kPlaybackConfidenceThreshold;
    }
    if (is_label(label, "counterclockwise")) {
        return kMuteConfidenceThreshold;
    }
    if (is_label(label, "backward")) {
        return kDangerousConfidenceThreshold;
    }
    return kTrackConfidenceThreshold;
}

static int64_t cooldown_for_label(const char *label)
{
    if (is_volume_label(label)) {
        return kVolumeCooldownUs;
    }
    if (is_track_label(label)) {
        return kTrackTriggeredCooldownUs;
    }
    if (is_label(label, "forward")) {
        return kPlaybackCooldownUs;
    }
    return kDangerousCooldownUs;
}

static void reset_gesture_candidate(void)
{
    s_candidate_index = SIZE_MAX;
    s_candidate_count = 0;
}

static void reset_volume_repeat(void)
{
    s_volume_repeat_index = SIZE_MAX;
    s_volume_repeat_count = 0;
}

static void reset_track_pending(void)
{
    s_track_pending_index = SIZE_MAX;
    s_track_pending_until_us = 0;
    s_track_return_ignore_until_us = 0;
    s_track_return_seen = false;
}

static void notify_debug_gesture(const char *label, const char *action, float score)
{
    esp_err_t ble_err = ble_service_notify_gesture(label, action, score);
    if (ble_err != ESP_OK) {
        ESP_LOGW(TAG, "BLE gesture notify failed: %s", esp_err_to_name(ble_err));
    }
}

static void send_hid_media_action(const char *action)
{
    esp_err_t hid_err = ble_service_send_media_action(action);
    if (hid_err != ESP_OK && hid_err != ESP_ERR_NOT_SUPPORTED && hid_err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "BLE HID media action failed: %s", esp_err_to_name(hid_err));
    }
}

static void update_gesture_event(const sensor_imu_window_t *window, size_t best_index, float best_score)
{
    const int64_t now_us = esp_timer_get_time();
    const char *label = ei_classifier_inferencing_categories[best_index];

    if (s_track_pending_index != SIZE_MAX && now_us >= s_track_pending_until_us) {
        printf("track_pending_expired,%" PRIu32 ",%" PRIu32 "\r\n",
               window->start_sequence,
               window->end_sequence);
        reset_track_pending();
    }

    if (is_idle_label(best_index) || best_score < confidence_threshold_for_label(label)) {
        if (s_track_pending_index != SIZE_MAX) {
            s_track_return_seen = true;
        }
        reset_gesture_candidate();
        if (s_locked_event_index != SIZE_MAX) {
            if (s_idle_since_us == 0) {
                s_idle_since_us = now_us;
            } else if ((now_us - s_idle_since_us) >= kIdleUnlockStableUs) {
                printf("event_lock_released_by_idle,%" PRIu32 ",%" PRIu32 "\r\n",
                   window->start_sequence,
                   window->end_sequence);
                s_locked_event_index = SIZE_MAX;
                s_idle_since_us = 0;
            }
        }
        return;
    }

    power_manager_notify_activity();
    s_idle_since_us = 0;

    if (is_track_label(label) &&
        s_track_pending_index != SIZE_MAX &&
        best_index != s_track_pending_index &&
        now_us < s_track_return_ignore_until_us) {
        printf("track_return_ignored,%" PRIu32 ",%" PRIu32 ",%s,%.3f,pending=%s\r\n",
               window->start_sequence,
               window->end_sequence,
               label,
               best_score,
               ei_classifier_inferencing_categories[s_track_pending_index]);
        s_track_return_seen = true;
        reset_gesture_candidate();
        return;
    }

    if (s_locked_event_index == best_index) {
        if (is_track_label(label) &&
            s_track_pending_index == best_index &&
            now_us < s_track_pending_until_us &&
            s_track_return_seen) {
            /* A confirmed return/release lets the second same-direction swipe pass. */
        } else if (is_volume_label(label) &&
            s_volume_repeat_index == best_index &&
            s_volume_repeat_count < kMaxVolumeRepeats) {
            /* Volume is intentionally allowed to repeat while the hand keeps moving. */
        } else {
            printf("event_suppressed_same_lock,%" PRIu32 ",%" PRIu32 ",%s,%.3f\r\n",
                   window->start_sequence,
                   window->end_sequence,
                   label,
                   best_score);
            reset_gesture_candidate();
            return;
        }
    }

    if (is_volume_label(label) &&
        s_volume_repeat_index == best_index &&
        s_volume_repeat_count >= kMaxVolumeRepeats) {
        printf("event_suppressed_same_lock,%" PRIu32 ",%" PRIu32 ",%s,%.3f\r\n",
               window->start_sequence,
               window->end_sequence,
               label,
               best_score);
        reset_gesture_candidate();
        return;
    }

    if (now_us < s_cooldown_until_us) {
        const int64_t cooldown_remaining_us = s_cooldown_until_us - now_us;
        if (cooldown_remaining_us >= kGestureSuppressPrintMinUs) {
            printf("event_suppressed,%" PRIu32 ",%" PRIu32 ",%s,%.3f,cooldown_ms=%" PRId64 "\r\n",
                   window->start_sequence,
                   window->end_sequence,
                   label,
                   best_score,
                   cooldown_remaining_us / 1000);
        }
        return;
    }

    if (s_candidate_index == best_index) {
        if (s_candidate_count < UINT8_MAX) {
            s_candidate_count++;
        }
    } else {
        s_candidate_index = best_index;
            s_candidate_count = 1;
    }

    const uint8_t consecutive_required = consecutive_required_for_label(label);
    if (s_candidate_count >= consecutive_required) {
        const char *action = gesture_action_for_label(label);

        if (is_track_label(label)) {
            if (s_track_pending_index == best_index && now_us < s_track_pending_until_us && s_track_return_seen) {
                printf("event,%" PRIu32 ",%" PRIu32 ",%s,%s,%.3f,double_tap\r\n",
                       window->start_sequence,
                       window->end_sequence,
                       label,
                       action,
                       best_score);
                notify_debug_gesture(label, action, best_score);
                send_hid_media_action(action);
                reset_track_pending();
                reset_volume_repeat();
                s_cooldown_until_us = now_us + kTrackTriggeredCooldownUs;
            } else if (s_track_pending_index == best_index && now_us < s_track_pending_until_us) {
                printf("track_wait_return,%" PRIu32 ",%" PRIu32 ",%s,%s,%.3f\r\n",
                       window->start_sequence,
                       window->end_sequence,
                       label,
                       action,
                       best_score);
            } else {
                s_track_pending_index = best_index;
                s_track_pending_until_us = now_us + kTrackDoubleTapWindowUs;
                s_track_return_ignore_until_us = now_us + kTrackReturnIgnoreUs;
                s_track_return_seen = false;
                printf("track_pending,%" PRIu32 ",%" PRIu32 ",%s,%s,%.3f,confirm_ms=%" PRId64 "\r\n",
                       window->start_sequence,
                       window->end_sequence,
                       label,
                       action,
                       best_score,
                       kTrackDoubleTapWindowUs / 1000);
                notify_debug_gesture(label, "track_pending", best_score);
                reset_volume_repeat();
                s_cooldown_until_us = now_us + kTrackFirstTapCooldownUs;
            }
        } else {
            printf("event,%" PRIu32 ",%" PRIu32 ",%s,%s,%.3f\r\n",
                   window->start_sequence,
                   window->end_sequence,
                   label,
                   action,
                   best_score);
            notify_debug_gesture(label, action, best_score);
            send_hid_media_action(action);

            if (is_volume_label(label)) {
                if (s_volume_repeat_index == best_index) {
                    if (s_volume_repeat_count < UINT8_MAX) {
                        s_volume_repeat_count++;
                    }
                } else {
                    s_volume_repeat_index = best_index;
                    s_volume_repeat_count = 1;
                }
            } else {
                reset_volume_repeat();
            }
            if (!is_track_label(label)) {
                reset_track_pending();
            }
            s_cooldown_until_us = now_us + cooldown_for_label(label);
        }
        reset_gesture_candidate();
        s_locked_event_index = best_index;
    }
}

static void run_inference_on_window(const sensor_imu_window_t *window)
{
    if (window == NULL || window->samples == NULL) {
        ESP_LOGW(TAG, "skip inference: empty window");
        return;
    }

    if (window->sample_count != EI_CLASSIFIER_RAW_SAMPLE_COUNT) {
        ESP_LOGW(TAG, "skip inference: expected %d samples, got %u",
                 EI_CLASSIFIER_RAW_SAMPLE_COUNT, window->sample_count);
        return;
    }

    fill_features_from_window(window);

    signal_t signal = {0};
    signal.get_data = get_signal_data;
    signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;

    ei_impulse_result_t result = {0};
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
    if (err != EI_IMPULSE_OK) {
        ESP_LOGE(TAG, "run_classifier failed: %d", err);
        return;
    }

    size_t best_index = 0;
    float best_score = result.classification[0].value;
    for (size_t i = 1; i < EI_CLASSIFIER_LABEL_COUNT; ++i) {
        if (result.classification[i].value > best_score) {
            best_index = i;
            best_score = result.classification[i].value;
        }
    }

    printf("pred,%" PRIu32 ",%" PRIu32 ",%s,%.3f,dsp_ms=%d,classify_ms=%d\r\n",
           window->start_sequence,
           window->end_sequence,
           ei_classifier_inferencing_categories[best_index],
           best_score,
           result.timing.dsp,
           result.timing.classification);

    update_gesture_event(window, best_index, best_score);
}

static void inference_task(void *arg)
{
    (void)arg;
    inference_window_msg_t *msg = NULL;

    ESP_LOGI(TAG, "inference_task started queue_len=%d", INFERENCE_QUEUE_LENGTH);

    while (true) {
        if (xQueueReceive(s_window_queue, &msg, portMAX_DELAY) != pdTRUE || msg == NULL) {
            continue;
        }

        sensor_imu_window_t window = {
            .start_sequence = msg->start_sequence,
            .end_sequence = msg->end_sequence,
            .sample_count = msg->sample_count,
            .samples = msg->samples,
        };
        run_inference_on_window(&window);
        free(msg);
        msg = NULL;
    }
}

esp_err_t gesture_inference_init(void)
{
    run_classifier_init();
    reset_gesture_candidate();
    s_cooldown_until_us = 0;
    s_locked_event_index = SIZE_MAX;
    s_idle_since_us = 0;
    reset_volume_repeat();
    reset_track_pending();
    ESP_LOGI(TAG, "Edge Impulse model ready: frame=%d raw_samples=%d axes=%d labels=%d",
             EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE,
             EI_CLASSIFIER_RAW_SAMPLE_COUNT,
             EI_CLASSIFIER_RAW_SAMPLES_PER_FRAME,
             EI_CLASSIFIER_LABEL_COUNT);
    return ESP_OK;
}

esp_err_t gesture_inference_start(void)
{
    if (s_inference_running) {
        return ESP_OK;
    }

    s_window_queue = xQueueCreate(INFERENCE_QUEUE_LENGTH, sizeof(inference_window_msg_t *));
    ESP_RETURN_ON_FALSE(s_window_queue != NULL, ESP_ERR_NO_MEM, TAG, "create inference queue failed");

    BaseType_t ok = xTaskCreate(inference_task, "inference_task", INFERENCE_TASK_STACK_SIZE,
                                NULL, INFERENCE_TASK_PRIORITY, &s_inference_task);
    if (ok != pdPASS) {
        vQueueDelete(s_window_queue);
        s_window_queue = NULL;
        return ESP_ERR_NO_MEM;
    }

    s_inference_running = true;
    return ESP_OK;
}

void gesture_inference_on_window(const sensor_imu_window_t *window, void *user_ctx)
{
    (void)user_ctx;

    if (window == NULL || window->samples == NULL) {
        ESP_LOGW(TAG, "drop inference window: empty window");
        return;
    }

    if (window->sample_count != EI_CLASSIFIER_RAW_SAMPLE_COUNT) {
        ESP_LOGW(TAG, "drop inference window: expected %d samples, got %u",
                 EI_CLASSIFIER_RAW_SAMPLE_COUNT, window->sample_count);
        return;
    }

    if (s_window_queue == NULL) {
        ESP_LOGW(TAG, "drop inference window: inference task not started");
        return;
    }

    inference_window_msg_t *msg = (inference_window_msg_t *)malloc(sizeof(inference_window_msg_t));
    if (msg == NULL) {
        ESP_LOGW(TAG, "drop inference window: alloc failed start=%" PRIu32 " end=%" PRIu32,
                 window->start_sequence,
                 window->end_sequence);
        return;
    }

    msg->start_sequence = window->start_sequence;
    msg->end_sequence = window->end_sequence;
    msg->sample_count = window->sample_count;
    memcpy(msg->samples, window->samples, sizeof(sensor_imu_frame_t) * window->sample_count);

    if (xQueueSend(s_window_queue, &msg, 0) != pdTRUE) {
        ESP_LOGW(TAG, "drop inference window: queue full start=%" PRIu32 " end=%" PRIu32,
                 window->start_sequence,
                 window->end_sequence);
        free(msg);
    }
}
