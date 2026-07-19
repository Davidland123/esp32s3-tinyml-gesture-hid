#include "ble_service.h"

#include <stdio.h>
#include <string.h>

#include "esp_check.h"
#include "esp_err.h"
#include "esp_hidd.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"
#include "os/os_mbuf.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "ble_service";

#define BLE_DEVICE_NAME "S3-Gesture"
#define GESTURE_VALUE_MAX_LEN 64
#define BLE_APPEARANCE_HID_GENERIC 0x03C0
#define BLE_UUID_HID_SERVICE 0x1812

static uint8_t s_own_addr_type;
static uint16_t s_conn_handle;
static bool s_connected;
static bool s_notify_enabled;
static uint16_t s_gesture_chr_handle;
static char s_last_gesture[GESTURE_VALUE_MAX_LEN] = "none,none,0.000";
static esp_hidd_dev_t *s_hid_dev;
static ble_hs_reset_fn *s_hid_reset_cb;
static ble_hs_sync_fn *s_hid_sync_cb;
static const ble_uuid16_t s_adv_service_uuids[] = {
    BLE_UUID16_INIT(BLE_UUID_HID_SERVICE),
};

static const ble_uuid128_t s_gesture_svc_uuid =
    BLE_UUID128_INIT(0x7d, 0x5d, 0x22, 0x4a, 0xe8, 0xe5, 0x4d, 0x9a,
                     0x9c, 0x46, 0x89, 0x14, 0x53, 0x01, 0x00, 0x01);

static const ble_uuid128_t s_gesture_chr_uuid =
    BLE_UUID128_INIT(0x7d, 0x5d, 0x22, 0x4a, 0xe8, 0xe5, 0x4d, 0x9a,
                     0x9c, 0x46, 0x89, 0x14, 0x53, 0x01, 0x00, 0x02);

enum {
    HID_RPT_ID_CONSUMER = 1,
    HID_CONSUMER_RPT_LEN = 1,
};

enum {
    HID_CC_NEXT_BIT = 0x01,
    HID_CC_PREVIOUS_BIT = 0x02,
    HID_CC_STOP_BIT = 0x04,
    HID_CC_PLAY_PAUSE_BIT = 0x08,
    HID_CC_MUTE_BIT = 0x10,
    HID_CC_VOLUME_UP_BIT = 0x20,
    HID_CC_VOLUME_DOWN_BIT = 0x40,
};

static const uint8_t s_hid_consumer_report_map[] = {
    0x05, 0x0C,                    /* Usage Page (Consumer) */
    0x09, 0x01,                    /* Usage (Consumer Control) */
    0xA1, 0x01,                    /* Collection (Application) */
    0x85, HID_RPT_ID_CONSUMER,     /*   Report ID */
    0x15, 0x00,                    /*   Logical Minimum (0) */
    0x25, 0x01,                    /*   Logical Maximum (1) */
    0x75, 0x01,                    /*   Report Size (1) */
    0x95, 0x07,                    /*   Report Count (7) */
    0x09, 0xB5,                    /*   Usage (Scan Next Track) */
    0x09, 0xB6,                    /*   Usage (Scan Previous Track) */
    0x09, 0xB7,                    /*   Usage (Stop) */
    0x09, 0xCD,                    /*   Usage (Play/Pause) */
    0x09, 0xE2,                    /*   Usage (Mute) */
    0x09, 0xE9,                    /*   Usage (Volume Increment) */
    0x09, 0xEA,                    /*   Usage (Volume Decrement) */
    0x81, 0x02,                    /*   Input (Data,Var,Abs) */
    0x95, 0x01,                    /*   Report Count (1) */
    0x81, 0x03,                    /*   Input (Const,Var,Abs) */
    0xC0,                          /* End Collection */
};

static esp_hid_raw_report_map_t s_hid_report_maps[] = {
    {
        .data = s_hid_consumer_report_map,
        .len = sizeof(s_hid_consumer_report_map),
    },
};

static const esp_hid_device_config_t s_hid_config = {
    .vendor_id = 0x16C0,
    .product_id = 0x05DF,
    .version = 0x0100,
    .device_name = BLE_DEVICE_NAME,
    .manufacturer_name = "TinyML",
    .serial_number = "S3-Gesture-001",
    .report_maps = s_hid_report_maps,
    .report_maps_len = 1,
};

static void ble_advertise(void);

static int gesture_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }

    int rc = os_mbuf_append(ctxt->om, s_last_gesture, strlen(s_last_gesture));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_gesture_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_gesture_chr_uuid.u,
                .access_cb = gesture_chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_gesture_chr_handle,
            },
            {0},
        },
    },
    {0},
};

static int gatt_init(void)
{
    ble_svc_gap_init();
    ble_svc_gatt_init();

    int rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0) {
        return rc;
    }

    return ble_gatts_add_svcs(s_gatt_svcs);
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_connected = true;
            s_conn_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "BLE connected handle=%u", s_conn_handle);
        } else {
            ESP_LOGW(TAG, "BLE connect failed status=%d", event->connect.status);
            ble_advertise();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "BLE disconnected reason=%d", event->disconnect.reason);
        s_connected = false;
        s_notify_enabled = false;
        s_conn_handle = 0;
        ble_advertise();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ESP_LOGI(TAG, "BLE advertising complete, restart");
        ble_advertise();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_gesture_chr_handle) {
            s_notify_enabled = event->subscribe.cur_notify;
            ESP_LOGI(TAG, "gesture notify %s", s_notify_enabled ? "enabled" : "disabled");
        }
        return 0;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "BLE MTU updated=%u", event->mtu.value);
        return 0;

    default:
        return 0;
    }
}

static void ble_advertise(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.tx_pwr_lvl_is_present = 1;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;
    fields.name = (uint8_t *)BLE_DEVICE_NAME;
    fields.name_len = strlen(BLE_DEVICE_NAME);
    fields.name_is_complete = 1;
    fields.uuids16 = s_adv_service_uuids;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;
    fields.appearance = BLE_APPEARANCE_HID_GENERIC;
    fields.appearance_is_present = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "set adv fields failed rc=%d", rc);
        return;
    }

    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                           &params, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "start adv failed rc=%d", rc);
        return;
    }

    ESP_LOGI(TAG, "BLE advertising as %s", BLE_DEVICE_NAME);
}

static void on_reset(int reason)
{
    ESP_LOGE(TAG, "BLE host reset reason=%d", reason);
    if (s_hid_reset_cb != NULL) {
        s_hid_reset_cb(reason);
    }
}

static void on_sync(void)
{
    if (s_hid_sync_cb != NULL) {
        s_hid_sync_cb();
    }

    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ensure BLE address failed rc=%d", rc);
        return;
    }

    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "infer BLE address type failed rc=%d", rc);
        return;
    }

    uint8_t addr[6] = {0};
    rc = ble_hs_id_copy_addr(s_own_addr_type, addr, NULL);
    if (rc == 0) {
        ESP_LOGI(TAG, "BLE address %02x:%02x:%02x:%02x:%02x:%02x",
                 addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
    }

    ble_advertise();
}

static void hid_event_cb(void *handler_args, esp_event_base_t base, int32_t id, void *event_data)
{
    (void)handler_args;
    (void)base;
    esp_hidd_event_t event = (esp_hidd_event_t)id;
    esp_hidd_event_data_t *param = (esp_hidd_event_data_t *)event_data;

    switch (event) {
    case ESP_HIDD_START_EVENT:
        ESP_LOGI(TAG, "BLE HID consumer control started");
        break;

    case ESP_HIDD_CONNECT_EVENT:
        ESP_LOGI(TAG, "BLE HID connected");
        break;

    case ESP_HIDD_DISCONNECT_EVENT:
        ESP_LOGI(TAG, "BLE HID disconnected reason=%d", param ? param->disconnect.reason : 0);
        break;

    case ESP_HIDD_PROTOCOL_MODE_EVENT:
        ESP_LOGI(TAG, "BLE HID protocol mode=%u", param ? param->protocol_mode.protocol_mode : 0);
        break;

    default:
        break;
    }
}

static void host_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "NimBLE host task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_service_start(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_RETURN_ON_ERROR(nvs_flash_erase(), TAG, "erase NVS failed");
        ret = nvs_flash_init();
    }
    ESP_RETURN_ON_ERROR(ret, TAG, "init NVS failed");

    ret = nimble_port_init();
    ESP_RETURN_ON_ERROR(ret, TAG, "init NimBLE failed");

    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    int rc = gatt_init();
    ESP_RETURN_ON_FALSE(rc == 0, ESP_FAIL, TAG, "init GATT failed rc=%d", rc);

    ret = esp_hidd_dev_init(&s_hid_config, ESP_HID_TRANSPORT_BLE, hid_event_cb, &s_hid_dev);
    ESP_RETURN_ON_ERROR(ret, TAG, "init BLE HID failed");

    s_hid_reset_cb = ble_hs_cfg.reset_cb;
    s_hid_sync_cb = ble_hs_cfg.sync_cb;
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;

    rc = ble_svc_gap_device_name_set(BLE_DEVICE_NAME);
    ESP_RETURN_ON_FALSE(rc == 0, ESP_FAIL, TAG, "set device name failed rc=%d", rc);

    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

esp_err_t ble_service_notify_gesture(const char *label, const char *action, float score)
{
    if (label == NULL || action == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    int len = snprintf(s_last_gesture, sizeof(s_last_gesture), "%s,%s,%.3f", label, action, score);
    if (len < 0) {
        return ESP_FAIL;
    }
    s_last_gesture[sizeof(s_last_gesture) - 1] = '\0';

    if (!s_connected || !s_notify_enabled) {
        return ESP_OK;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(s_last_gesture, strlen(s_last_gesture));
    if (om == NULL) {
        return ESP_ERR_NO_MEM;
    }

    int rc = ble_gatts_notify_custom(s_conn_handle, s_gesture_chr_handle, om);
    if (rc != 0) {
        ESP_LOGW(TAG, "notify gesture failed rc=%d", rc);
        return ESP_FAIL;
    }

    return ESP_OK;
}

static uint8_t media_report_bit_for_action(const char *action)
{
    if (strcmp(action, "next") == 0) {
        return HID_CC_NEXT_BIT;
    }
    if (strcmp(action, "previous") == 0) {
        return HID_CC_PREVIOUS_BIT;
    }
    if (strcmp(action, "stop") == 0) {
        return HID_CC_STOP_BIT;
    }
    if (strcmp(action, "play_pause") == 0) {
        return HID_CC_PLAY_PAUSE_BIT;
    }
    if (strcmp(action, "mute_toggle") == 0) {
        return HID_CC_MUTE_BIT;
    }
    if (strcmp(action, "volume_up") == 0) {
        return HID_CC_VOLUME_UP_BIT;
    }
    if (strcmp(action, "volume_down") == 0) {
        return HID_CC_VOLUME_DOWN_BIT;
    }
    return 0;
}

esp_err_t ble_service_send_media_action(const char *action)
{
    if (action == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint8_t pressed_bit = media_report_bit_for_action(action);
    if (pressed_bit == 0) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (s_hid_dev == NULL || !esp_hidd_dev_connected(s_hid_dev)) {
        ESP_LOGW(TAG, "skip HID media action %s: HID not connected", action);
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t report[HID_CONSUMER_RPT_LEN] = {pressed_bit};
    esp_err_t ret = esp_hidd_dev_input_set(s_hid_dev, 0, HID_RPT_ID_CONSUMER,
                                           report, sizeof(report));
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "send HID media press %s failed: %s", action, esp_err_to_name(ret));
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(50));

    report[0] = 0;
    ret = esp_hidd_dev_input_set(s_hid_dev, 0, HID_RPT_ID_CONSUMER,
                                 report, sizeof(report));
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "send HID media release %s failed: %s", action, esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "HID media action sent: %s", action);
    return ESP_OK;
}
