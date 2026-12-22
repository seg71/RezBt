#include "toy_connector.h"

#include <stdlib.h>
#include <string.h>
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_check.h"
#include "esp_gap_ble_api.h"
#include "esp_gattc_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "toy_connector";

// Amorelie Joy protocol (see buttplug.io): commands are written to 0xffe3,
// the toy answers with notifications on 0xffe2.
//   [0x03]              once after connecting; answered with [0x03, battery %],
//                       which the toy repeats by itself when the charge changes
//   [0x01, 0x01, speed] steady vibration, speed 0-100 (echoed back)
#define JOY_SERVICE_UUID 0xffe0
#define JOY_TX_UUID      0xffe3
#define JOY_RX_UUID      0xffe2
#define JOY_REPLY_BATTERY 0x03
#define GATTC_APP_ID       1
#define SCAN_SECONDS       20
#define RESCAN_AFTER_LOSS  60
#define WRITE_TIMEOUT_MS   500
#define MAX_CHARS          10
#define NOT_SENT           0xFF

// The toys advertise their model id as a hex string in the device name.
static const struct {
    uint16_t id;
    const char *name;
} known_models[] = {
    {0x4D01, "Amorelie Joy Shimmer"}, {0x4D02, "Amorelie Joy Move"},
    {0x4D03, "Amorelie Joy Grow"},    {0x4D04, "Amorelie Joy Shuffle"},
    {0x4D05, "Amorelie Joy Cha-Cha"}, {0x4D06, "Amorelie Joy Boogie"},
    {0x4D07, "Amorelie Joy Salsa"},
};

typedef enum { SLOT_FREE, SLOT_CONNECTING, SLOT_DISCOVERING, SLOT_READY } slot_state_t;

typedef struct {
    slot_state_t state;
    esp_bd_addr_t bda;
    uint16_t model;
    uint16_t conn_id;
    uint16_t service_handle; // 0 until the Joy service was found
    uint16_t tx_handle;
    uint16_t rx_handle;
    uint8_t battery;         // percent, TOY_BATTERY_UNKNOWN until the toy told us
    uint8_t last_sent;       // last intensity written (0-100) or NOT_SENT
    bool write_pending;
    TickType_t write_tick;
    TickType_t hold_until;   // lets the "connected" buzz play out
} toy_slot_t;

static toy_slot_t s_toys[TOY_CONNECTOR_MAX_TOYS];
static esp_gatt_if_t s_gattc_if = ESP_GATT_IF_NONE;
static bool s_scanning;
static bool s_connecting;
static TickType_t s_scan_deadline;

static esp_ble_scan_params_t s_scan_params = {
    .scan_type = BLE_SCAN_TYPE_ACTIVE,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
    .scan_interval = 0x50,
    .scan_window = 0x30,
    .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
};

/* ---- slot helpers ---- */

static toy_slot_t *slot_by_state(slot_state_t state)
{
    for (int i = 0; i < TOY_CONNECTOR_MAX_TOYS; i++) {
        if (s_toys[i].state == state) {
            return &s_toys[i];
        }
    }
    return NULL;
}

static toy_slot_t *slot_by_address(const esp_bd_addr_t bda)
{
    for (int i = 0; i < TOY_CONNECTOR_MAX_TOYS; i++) {
        if (s_toys[i].state != SLOT_FREE && memcmp(s_toys[i].bda, bda, sizeof(esp_bd_addr_t)) == 0) {
            return &s_toys[i];
        }
    }
    return NULL;
}

static toy_slot_t *slot_by_conn(uint16_t conn_id)
{
    for (int i = 0; i < TOY_CONNECTOR_MAX_TOYS; i++) {
        if (s_toys[i].state >= SLOT_DISCOVERING && s_toys[i].conn_id == conn_id) {
            return &s_toys[i];
        }
    }
    return NULL;
}

static void write_tx(toy_slot_t *toy, const uint8_t *data, uint16_t len)
{
    esp_err_t err = esp_ble_gattc_write_char(s_gattc_if, toy->conn_id, toy->tx_handle, len, (uint8_t *)data,
                                             ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Write failed: %s", esp_err_to_name(err));
    }
}

/* ---- scanning ---- */

static void extend_scan_window(uint32_t seconds)
{
    s_scan_deadline = xTaskGetTickCount() + pdMS_TO_TICKS(seconds * 1000);
}

// Scan while nothing is connected or while a pairing window is open.
static void update_scan(void)
{
    if (s_gattc_if == ESP_GATT_IF_NONE || s_scanning || s_connecting || !slot_by_state(SLOT_FREE)) {
        return;
    }
    bool window_open = (int32_t)(s_scan_deadline - xTaskGetTickCount()) > 0;
    if (!window_open && slot_by_state(SLOT_READY)) {
        return;
    }
    if (esp_ble_gap_start_scanning(SCAN_SECONDS) == ESP_OK) {
        s_scanning = true;
    }
}

// Returns the model id if the advertisement belongs to a supported toy.
static uint16_t match_model(uint8_t *adv, uint16_t len)
{
    uint8_t name_len = 0;
    uint8_t *name = esp_ble_resolve_adv_data_by_type(adv, len, ESP_BLE_AD_TYPE_NAME_CMPL, &name_len);
    if (!name || name_len == 0) {
        return 0;
    }
    char text[32];
    if (name_len >= sizeof(text)) {
        name_len = sizeof(text) - 1;
    }
    memcpy(text, name, name_len);
    text[name_len] = '\0';

    uint16_t id = (uint16_t)strtol(text, NULL, 16);
    for (size_t i = 0; i < sizeof(known_models) / sizeof(known_models[0]); i++) {
        if (id == known_models[i].id) {
            ESP_LOGI(TAG, "Found %s", known_models[i].name);
            return id;
        }
    }
    return 0;
}

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
        update_scan();
        break;

    case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
        if (param->scan_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(TAG, "Failed to start scanning: %d", param->scan_start_cmpl.status);
            s_scanning = false;
        }
        break;

    case ESP_GAP_BLE_SCAN_RESULT_EVT:
        if (param->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_CMPL_EVT) {
            s_scanning = false;
            update_scan();
        } else if (param->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_RES_EVT && !s_connecting) {
            toy_slot_t *toy = slot_by_state(SLOT_FREE);
            if (!toy || slot_by_address(param->scan_rst.bda)) {
                break;
            }
            uint16_t model = match_model(param->scan_rst.ble_adv,
                                         param->scan_rst.adv_data_len + param->scan_rst.scan_rsp_len);
            if (!model) {
                break;
            }
            // Bluedroid cannot scan and connect at once; scanning resumes afterwards.
            memset(toy, 0, sizeof(*toy));
            memcpy(toy->bda, param->scan_rst.bda, sizeof(esp_bd_addr_t));
            toy->model = model;
            toy->state = SLOT_CONNECTING;
            s_connecting = true;
            s_scanning = false;
            esp_ble_gap_stop_scanning();
            esp_ble_gattc_open(s_gattc_if, toy->bda, param->scan_rst.ble_addr_type, true);
        }
        break;

    default:
        break;
    }
}

/* ---- GATT client ---- */

static void release_toy(const esp_bd_addr_t bda)
{
    toy_slot_t *toy = slot_by_address(bda);
    if (!toy) {
        return;
    }
    if (toy->state == SLOT_CONNECTING) {
        s_connecting = false;
    } else {
        ESP_LOGI(TAG, "Device disconnected");
        extend_scan_window(RESCAN_AFTER_LOSS);
    }
    toy->state = SLOT_FREE;
    update_scan();
}

// Service discovery finished: look up the TX characteristic and greet the toy.
static void finish_discovery(toy_slot_t *toy)
{
    esp_gattc_char_elem_t chars[MAX_CHARS];
    uint16_t count = MAX_CHARS;

    if (toy->service_handle &&
        esp_ble_gattc_get_all_char(s_gattc_if, toy->conn_id, toy->service_handle, 0xFFFF, chars, &count, 0) ==
            ESP_GATT_OK) {
        for (int i = 0; i < count; i++) {
            if (chars[i].uuid.len == ESP_UUID_LEN_16 && chars[i].uuid.uuid.uuid16 == JOY_TX_UUID) {
                toy->tx_handle = chars[i].char_handle;
            }
            if (chars[i].uuid.len == ESP_UUID_LEN_16 && chars[i].uuid.uuid.uuid16 == JOY_RX_UUID) {
                toy->rx_handle = chars[i].char_handle;
            }
        }
    }
    if (!toy->tx_handle) {
        ESP_LOGE(TAG, "Not a supported Amorelie device, disconnecting");
        esp_ble_gattc_close(s_gattc_if, toy->conn_id);
        return;
    }

    // Battery level and command echoes arrive as notifications.
    toy->battery = TOY_BATTERY_UNKNOWN;
    if (toy->rx_handle) {
        esp_bt_uuid_t cccd = {.len = ESP_UUID_LEN_16, .uuid = {.uuid16 = ESP_GATT_UUID_CHAR_CLIENT_CONFIG}};
        esp_gattc_descr_elem_t descr;
        uint16_t descr_count = 1;
        uint8_t enable[] = {0x01, 0x00};
        esp_ble_gattc_register_for_notify(s_gattc_if, toy->bda, toy->rx_handle);
        if (esp_ble_gattc_get_descr_by_char_handle(s_gattc_if, toy->conn_id, toy->rx_handle, cccd, &descr,
                                                   &descr_count) == ESP_GATT_OK && descr_count > 0) {
            esp_ble_gattc_write_char_descr(s_gattc_if, toy->conn_id, descr.handle, sizeof(enable), enable,
                                           ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
        }
    }

    static const uint8_t init_cmd[] = {0x03};
    static const uint8_t hello_buzz[] = {0x01, 0x01, 100};
    write_tx(toy, init_cmd, sizeof(init_cmd));
    write_tx(toy, hello_buzz, sizeof(hello_buzz));
    toy->last_sent = NOT_SENT; // toy_connector_vibrate() restores the real level
    toy->hold_until = xTaskGetTickCount() + pdMS_TO_TICKS(150);
    toy->state = SLOT_READY;
    ESP_LOGI(TAG, "Device 0x%04X ready", toy->model);
}

static void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if, esp_ble_gattc_cb_param_t *param)
{
    toy_slot_t *toy;

    switch (event) {
    case ESP_GATTC_REG_EVT:
        s_gattc_if = gattc_if;
        esp_ble_gap_set_scan_params(&s_scan_params);
        break;

    case ESP_GATTC_OPEN_EVT:
        s_connecting = false;
        toy = slot_by_address(param->open.remote_bda);
        if (!toy) {
            break;
        }
        if (param->open.status == ESP_GATT_OK) {
            toy->conn_id = param->open.conn_id;
            toy->state = SLOT_DISCOVERING;
            esp_ble_gattc_search_service(gattc_if, toy->conn_id, NULL);
        } else {
            ESP_LOGW(TAG, "Connecting failed, status=%d", param->open.status);
            toy->state = SLOT_FREE;
            update_scan();
        }
        break;

    case ESP_GATTC_SEARCH_RES_EVT:
        toy = slot_by_conn(param->search_res.conn_id);
        if (toy && param->search_res.srvc_id.uuid.len == ESP_UUID_LEN_16 &&
            param->search_res.srvc_id.uuid.uuid.uuid16 == JOY_SERVICE_UUID) {
            toy->service_handle = param->search_res.start_handle;
        }
        break;

    case ESP_GATTC_SEARCH_CMPL_EVT:
        toy = slot_by_conn(param->search_cmpl.conn_id);
        if (toy && toy->state == SLOT_DISCOVERING) {
            finish_discovery(toy);
            update_scan();
        }
        break;

    case ESP_GATTC_WRITE_CHAR_EVT:
        toy = slot_by_conn(param->write.conn_id);
        if (toy) {
            toy->write_pending = false;
        }
        break;

    case ESP_GATTC_NOTIFY_EVT:
        toy = slot_by_conn(param->notify.conn_id);
        if (toy && param->notify.handle == toy->rx_handle && param->notify.value_len >= 2 &&
            param->notify.value[0] == JOY_REPLY_BATTERY) {
            toy->battery = param->notify.value[1];
        }
        break;

    case ESP_GATTC_DISCONNECT_EVT:
        release_toy(param->disconnect.remote_bda);
        break;

    case ESP_GATTC_CLOSE_EVT:
        release_toy(param->close.remote_bda);
        break;

    default:
        break;
    }
}

/* ---- public interface ---- */

esp_err_t toy_connector_init(void)
{
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();

    ESP_RETURN_ON_ERROR(esp_bt_controller_init(&bt_cfg), TAG, "controller init failed");
    ESP_RETURN_ON_ERROR(esp_bt_controller_enable(ESP_BT_MODE_BLE), TAG, "controller enable failed");
    ESP_RETURN_ON_ERROR(esp_bluedroid_init(), TAG, "bluedroid init failed");
    ESP_RETURN_ON_ERROR(esp_bluedroid_enable(), TAG, "bluedroid enable failed");
    ESP_RETURN_ON_ERROR(esp_ble_gap_register_callback(gap_event_handler), TAG, "gap register failed");
    ESP_RETURN_ON_ERROR(esp_ble_gattc_register_callback(gattc_event_handler), TAG, "gattc register failed");
    // Scanning starts from the callbacks once the registration went through.
    ESP_RETURN_ON_ERROR(esp_ble_gattc_app_register(GATTC_APP_ID), TAG, "gattc app register failed");
    return ESP_OK;
}

void toy_connector_start_scan(void)
{
    extend_scan_window(SCAN_SECONDS);
    update_scan();
}

void toy_connector_disconnect_all(void)
{
    for (int i = 0; i < TOY_CONNECTOR_MAX_TOYS; i++) {
        if (s_toys[i].state >= SLOT_DISCOVERING) {
            esp_ble_gattc_close(s_gattc_if, s_toys[i].conn_id);
        }
    }
}

bool toy_connector_is_scanning(void)
{
    return s_scanning || s_connecting;
}

int toy_connector_get_toys(toy_info_t *toys, int max)
{
    int count = 0;
    for (int i = 0; i < TOY_CONNECTOR_MAX_TOYS; i++) {
        if (s_toys[i].state != SLOT_READY) {
            continue;
        }
        if (toys && count < max) {
            memcpy(toys[count].address, s_toys[i].bda, 6);
            toys[count].model = s_toys[i].model;
            toys[count].battery = s_toys[i].battery;
        }
        count++;
    }
    return count;
}

void toy_connector_vibrate(uint8_t strength)
{
    // Any non-zero strength must stay non-zero on the toy's 0-100 scale.
    uint8_t intensity = (strength * 100 + 254) / 255;
    TickType_t now = xTaskGetTickCount();

    for (int i = 0; i < TOY_CONNECTOR_MAX_TOYS; i++) {
        toy_slot_t *toy = &s_toys[i];
        if (toy->state != SLOT_READY || toy->last_sent == intensity || (int32_t)(toy->hold_until - now) > 0) {
            continue;
        }
        if (toy->write_pending && now - toy->write_tick < pdMS_TO_TICKS(WRITE_TIMEOUT_MS)) {
            continue; // still waiting for the previous write, the latest value wins
        }
        const uint8_t command[] = {0x01, 0x01, intensity};
        toy->write_pending = true;
        toy->write_tick = now;
        toy->last_sent = intensity;
        write_tx(toy, command, sizeof(command));
    }
}
