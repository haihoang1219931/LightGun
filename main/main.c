#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_timer.h"
#include "esp_log.h"

// NimBLE Stack for Wireless BLE Composite HID + Telemetry
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "services/dis/ble_svc_dis.h"
#include "store/config/ble_store_config.h"
void ble_store_config_init(void);

static const char *TAG = "IR_GUN_C3";

// --- IR Camera Pins (RST tied to 3V3) ---
#define SDA_PIN GPIO_NUM_2 // + 6.78k pull-up to 3V3
#define SCL_PIN GPIO_NUM_3 // + 6.78k pull-up to 3V3
#define CLK_PIN GPIO_NUM_4 // 20 MHz clock output

// --- 8 Controller Buttons (Active-Low to GND; GPIO 9 Unused) ---
#define BTN_FIRE_PIN GPIO_NUM_0    // Fire (Left Mouse Click)
#define BTN_RELOAD_PIN GPIO_NUM_1  // Reload (Right Mouse Click)
#define BTN_UP_PIN GPIO_NUM_5      // D-Pad Up (Calib: Top-Left)
#define BTN_RIGHT_PIN GPIO_NUM_6   // D-Pad Right (Calib: Top-Right)
#define BTN_DOWN_PIN GPIO_NUM_7    // D-Pad Down (Calib: Bottom-Right)
#define BTN_LEFT_PIN GPIO_NUM_21   // D-Pad Left (Calib: Bottom-Left)
#define BTN_BACK_PIN GPIO_NUM_10   // Back / Esc
#define BTN_ACCEPT_PIN GPIO_NUM_20 // Accept / Enter

// --- Single Complementary Mode LED Pin ---
#define LED_MODE_PIN GPIO_NUM_8 // HIGH = Play LED ON, LOW = Calib LED ON, INPUT = Both OFF

#define I2C_PORT I2C_NUM_0
#define I2C_FREQ_HZ 400000
#define IR_ADDR 0x58
#define CALIB_MAGIC 0xCAFE5678
#define HOLD_3SEC_MS 3000

typedef struct
{
    float x, y;
    float s;
    bool valid;
} Point2D;

typedef struct
{
    float h[8];
    uint32_t magic;
} CalibMatrix_t;

static i2c_master_bus_handle_t bus_handle = NULL;
static i2c_master_dev_handle_t dev_handle = NULL;
static CalibMatrix_t calib_data = {
    .h = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f},
    .magic = 0};

// --- BLE HID & Telemetry Handles ---
static uint16_t hid_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t hid_mouse_handle;
static uint16_t hid_kbd_handle;
static bool hid_mouse_notify = false;
static bool hid_kbd_notify = false;
static uint8_t own_addr_type;

static uint16_t telem_val_handle;
static bool telem_notify_enabled = false;

typedef struct __attribute__((packed))
{
    uint8_t mode;    // 0 = Play, 1 = Calib
    uint8_t buttons; // Bitmask of all 8 buttons
    uint8_t status;  // Bits 0..3 = calibrated corners, Bit 4 = tracking valid
    uint8_t reserved;
    uint16_t ir_x[4]; // 4 IR dot X coordinates (screen-aligned)
    uint16_t ir_y[4]; // 4 IR dot Y coordinates (screen-aligned)
} ble_gun_telemetry_t;

static ble_gun_telemetry_t latest_telem = {0};

// Composite HID Descriptor: Report ID 1 = Absolute Mouse, Report ID 2 = Standard Keyboard
static const uint8_t hid_report_map[] = {
    // Report ID 1: Absolute Mouse (Buttons + X, Y 0..32767)
    0x05, 0x01,       // Usage Page (Generic Desktop)
    0x09, 0x02,       // Usage (Mouse)
    0xA1, 0x01,       // Collection (Application)
    0x85, 0x01,       //   Report ID (1)
    0x09, 0x01,       //   Usage (Pointer)
    0xA1, 0x00,       //   Collection (Physical)
    0x05, 0x09,       //     Usage Page (Buttons)
    0x19, 0x01,       //     Usage Minimum (1)
    0x29, 0x03,       //     Usage Maximum (3)
    0x15, 0x00,       //     Logical Minimum (0)
    0x25, 0x01,       //     Logical Maximum (1)
    0x75, 0x01,       //     Report Size (1)
    0x95, 0x03,       //     Report Count (3)
    0x81, 0x02,       //     Input (Data, Variable, Absolute)
    0x95, 0x05,       //     Report Count (5) -> 5-bit padding
    0x81, 0x03,       //     Input (Constant)
    0x05, 0x01,       //     Usage Page (Generic Desktop)
    0x09, 0x30,       //     Usage (X)
    0x09, 0x31,       //     Usage (Y)
    0x15, 0x00,       //     Logical Minimum (0)
    0x26, 0xFF, 0x7F, //     Logical Maximum (32767)
    0x75, 0x10,       //     Report Size (16)
    0x95, 0x02,       //     Report Count (2)
    0x81, 0x02,       //     Input (Data, Variable, Absolute)
    0xC0,             //   End Collection
    0xC0,             // End Collection

    // Report ID 2: Standard 6-Key Keyboard (Up, Down, Left, Right, Enter, Esc)
    0x05, 0x01, // Usage Page (Generic Desktop)
    0x09, 0x06, // Usage (Keyboard)
    0xA1, 0x01, // Collection (Application)
    0x85, 0x02, //   Report ID (2)
    0x05, 0x07, //   Usage Page (Key Codes)
    0x19, 0xE0, //   Usage Minimum (224)
    0x29, 0xE7, //   Usage Maximum (231)
    0x15, 0x00, //   Logical Minimum (0)
    0x25, 0x01, //   Logical Maximum (1)
    0x75, 0x01, //   Report Size (1)
    0x95, 0x08, //   Report Count (8)
    0x81, 0x02, //   Input (Data, Variable, Absolute) -> Modifier byte
    0x95, 0x01, //   Report Count (1)
    0x75, 0x08, //   Report Size (8)
    0x81, 0x01, //   Input (Constant) -> Reserved byte
    0x95, 0x06, //   Report Count (6)
    0x75, 0x08, //   Report Size (8)
    0x15, 0x00, //   Logical Minimum (0)
    0x25, 0x65, //   Logical Maximum (101)
    0x05, 0x07, //   Usage Page (Key Codes)
    0x19, 0x00, //   Usage Minimum (0)
    0x29, 0x65, //   Usage Maximum (101)
    0x81, 0x00, //   Input (Data, Array) -> 6 keycodes
    0xC0        // End Collection
};

static const uint8_t hid_info_val[] = {0x11, 0x01, 0x00, 0x03};
static const uint8_t hid_ref_mouse[] = {0x01, 0x01}; // Report ID 1, Input Report
static const uint8_t hid_ref_kbd[] = {0x02, 0x01};   // Report ID 2, Input Report
static uint8_t hid_protocol_mode = 1;

typedef struct __attribute__((packed))
{
    uint8_t buttons;
    uint16_t x;
    uint16_t y;
} ble_abs_mouse_report_t;

static ble_abs_mouse_report_t latest_mouse_rep = {0};
static uint8_t latest_kbd_rep[8] = {0};
static int64_t ble_connect_ms = 0;

static int hid_chr_access_cb(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint16_t uuid16 = ble_uuid_u16(ctxt->chr->uuid);
    switch (uuid16)
    {
    case 0x2A4A:
        return os_mbuf_append(ctxt->om, hid_info_val, sizeof(hid_info_val)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    case 0x2A4B:
        return os_mbuf_append(ctxt->om, hid_report_map, sizeof(hid_report_map)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    case 0x2A4D:
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
        {
            if (attr_handle == hid_kbd_handle)
                return os_mbuf_append(ctxt->om, latest_kbd_rep, sizeof(latest_kbd_rep)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
            return os_mbuf_append(ctxt->om, &latest_mouse_rep, sizeof(latest_mouse_rep)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        return 0;
    case 0x2A4E:
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
            return os_mbuf_append(ctxt->om, &hid_protocol_mode, 1) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        return 0;
    default:
        return 0;
    }
}

static int hid_dsc_mouse_cb(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    return os_mbuf_append(ctxt->om, hid_ref_mouse, sizeof(hid_ref_mouse)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int hid_dsc_kbd_cb(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    return os_mbuf_append(ctxt->om, hid_ref_kbd, sizeof(hid_ref_kbd)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static const uint8_t battery_level_val = 100;
static const uint8_t pnp_id_val[] = {0x02, 0xAC, 0x05, 0x2C, 0x02, 0x10, 0x01};

static int bas_dis_access_cb(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint16_t uuid16 = ble_uuid_u16(ctxt->chr->uuid);
    if (uuid16 == 0x2A19)
        return os_mbuf_append(ctxt->om, &battery_level_val, 1) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    if (uuid16 == 0x2A50)
        return os_mbuf_append(ctxt->om, pnp_id_val, sizeof(pnp_id_val)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    return 0;
}

static int telem_access_cb(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
    {
        return os_mbuf_append(ctxt->om, &latest_telem, sizeof(latest_telem)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    return 0;
}

static void send_ble_telemetry(const ble_gun_telemetry_t *pkt)
{
    if (hid_conn_handle == BLE_HS_CONN_HANDLE_NONE || !telem_notify_enabled)
        return;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(pkt, sizeof(ble_gun_telemetry_t));
    if (om)
        ble_gatts_notify_custom(hid_conn_handle, telem_val_handle, om);
}

static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    {.type = BLE_GATT_SVC_TYPE_PRIMARY,
     .uuid = BLE_UUID16_DECLARE(0x180F),
     .characteristics = (struct ble_gatt_chr_def[]){
         {.uuid = BLE_UUID16_DECLARE(0x2A19), .access_cb = bas_dis_access_cb, .flags = BLE_GATT_CHR_F_READ},
         {0}}},
    {.type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = BLE_UUID16_DECLARE(0x180A), .characteristics = (struct ble_gatt_chr_def[]){{.uuid = BLE_UUID16_DECLARE(0x2A50), .access_cb = bas_dis_access_cb, .flags = BLE_GATT_CHR_F_READ}, {0}}},
    {.type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = BLE_UUID16_DECLARE(0x1812), .characteristics = (struct ble_gatt_chr_def[]){{.uuid = BLE_UUID16_DECLARE(0x2A4A), .access_cb = hid_chr_access_cb, .flags = BLE_GATT_CHR_F_READ}, {.uuid = BLE_UUID16_DECLARE(0x2A4B), .access_cb = hid_chr_access_cb, .flags = BLE_GATT_CHR_F_READ}, {.uuid = BLE_UUID16_DECLARE(0x2A4E), .access_cb = hid_chr_access_cb, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE_NO_RSP}, {.uuid = BLE_UUID16_DECLARE(0x2A4C), .access_cb = hid_chr_access_cb, .flags = BLE_GATT_CHR_F_WRITE_NO_RSP}, {.uuid = BLE_UUID16_DECLARE(0x2A4D), .access_cb = hid_chr_access_cb, .val_handle = &hid_mouse_handle, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY, .descriptors = (struct ble_gatt_dsc_def[]){{.uuid = BLE_UUID16_DECLARE(0x2908), .att_flags = BLE_ATT_F_READ, .access_cb = hid_dsc_mouse_cb}, {0}}}, {.uuid = BLE_UUID16_DECLARE(0x2A4D), .access_cb = hid_chr_access_cb, .val_handle = &hid_kbd_handle, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY, .descriptors = (struct ble_gatt_dsc_def[]){{.uuid = BLE_UUID16_DECLARE(0x2908), .att_flags = BLE_ATT_F_READ, .access_cb = hid_dsc_kbd_cb}, {0}}}, {0}}},
    {.type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = BLE_UUID16_DECLARE(0xFFF0), .characteristics = (struct ble_gatt_chr_def[]){{
                                                                                                                               .uuid = BLE_UUID16_DECLARE(0xFFF1),
                                                                                                                               .access_cb = telem_access_cb,
                                                                                                                               .val_handle = &telem_val_handle,
                                                                                                                               .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                                                                                                                           },
                                                                                                                           {0}}},
    {0}};
static void send_ble_mouse(uint8_t buttons, uint16_t x, uint16_t y)
{
    if (hid_conn_handle == BLE_HS_CONN_HANDLE_NONE || !hid_mouse_notify)
        return;
    if (((esp_timer_get_time() / 1000) - ble_connect_ms) < 400)
        return;
    latest_mouse_rep.buttons = buttons;
    latest_mouse_rep.x = x;
    latest_mouse_rep.y = y;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(&latest_mouse_rep, sizeof(latest_mouse_rep));
    if (om)
        ble_gatts_notify_custom(hid_conn_handle, hid_mouse_handle, om);
}
static void send_ble_keyboard(const uint8_t keys[6])
{
    if (hid_conn_handle == BLE_HS_CONN_HANDLE_NONE || !hid_kbd_notify)
        return;
    if (((esp_timer_get_time() / 1000) - ble_connect_ms) < 400)
        return;
    memset(latest_kbd_rep, 0, sizeof(latest_kbd_rep));
    memcpy(&latest_kbd_rep[2], keys, 6);
    struct os_mbuf *om = ble_hs_mbuf_from_flat(latest_kbd_rep, sizeof(latest_kbd_rep));
    if (om)
        ble_gatts_notify_custom(hid_conn_handle, hid_kbd_handle, om);
}
static void ble_app_advertise(void);
static int ble_gap_event_cb(struct ble_gap_event *event, void *arg)
{
    switch (event->type)
    {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0)
        {
            ble_connect_ms = esp_timer_get_time() / 1000;
            hid_conn_handle = event->connect.conn_handle;
            ble_gap_security_initiate(hid_conn_handle);
            struct ble_gap_upd_params conn_params = {
                .itvl_min = 6, // 7.5ms
                .itvl_max = 9, // 11.25ms
                .latency = 0,
                .supervision_timeout = 200,
            };
            ble_gap_update_params(hid_conn_handle, &conn_params);
        }
        else
        {
            ble_app_advertise();
        }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        hid_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        hid_mouse_notify = false;
        hid_kbd_notify = false;
        telem_notify_enabled = false;
        ble_app_advertise();
        return 0;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == hid_mouse_handle)
            hid_mouse_notify = event->subscribe.cur_notify;
        if (event->subscribe.attr_handle == hid_kbd_handle)
            hid_kbd_notify = event->subscribe.cur_notify;
        if (event->subscribe.attr_handle == telem_val_handle)
            telem_notify_enabled = event->subscribe.cur_notify;
        return 0;
    case BLE_GAP_EVENT_REPEAT_PAIRING:
    {
        struct ble_gap_conn_desc desc;
        if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0)
        {
            ble_store_util_delete_peer(&desc.peer_id_addr);
        }
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }
    case BLE_GAP_EVENT_ENC_CHANGE:
        if (event->enc_change.status == 0)
        {
            hid_mouse_notify = true;
            hid_kbd_notify = true;
            ESP_LOGI(TAG, "Link encrypted! Mouse & Keyboard active.");
        }
        return 0;
    default:
        return 0;
    }
}
static void ble_app_advertise(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.appearance = 0x03C2;
    fields.appearance_is_present = 1;
    fields.uuids16 = (ble_uuid16_t[]){BLE_UUID16_INIT(0x1812)};
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;
    const char *name = "C3-Gun";
    fields.name = (uint8_t *)name;
    fields.name_len = strlen(name);
    fields.name_is_complete = 1;
    if (ble_gap_adv_set_fields(&fields) != 0)
        return;
    struct ble_gap_adv_params adv_params = {0};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &adv_params, ble_gap_event_cb, NULL);
}
static void ble_on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0)
        return;
    rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0)
        return;
    ble_app_advertise();
}
static void nimble_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}
// --- NVS Flash Storage ---
static void save_calib_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open("ir_gun", NVS_READWRITE, &handle) == ESP_OK)
    {
        calib_data.magic = CALIB_MAGIC;
        nvs_set_blob(handle, "homography", &calib_data, sizeof(CalibMatrix_t));
        nvs_commit(handle);
        nvs_close(handle);
    }
}
static bool load_calib_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open("ir_gun", NVS_READONLY, &handle) != ESP_OK)
        return false;
    size_t sz = sizeof(CalibMatrix_t);
    esp_err_t err = nvs_get_blob(handle, "homography", &calib_data, &sz);
    nvs_close(handle);
    return (err == ESP_OK && calib_data.magic == CALIB_MAGIC);
}
// --- Homography & 4-Point Recovery Math ---
static bool solve_homography(const Point2D src[4], const Point2D dst[4], float h[8])
{
    float A[8][9] = {0};
    for (int i = 0; i < 4; i++)
    {
        float x = src[i].x, y = src[i].y;
        float u = dst[i].x, v = dst[i].y;
        A[2 * i][0] = x;
        A[2 * i][1] = y;
        A[2 * i][2] = 1.0f;
        A[2 * i][6] = -u * x;
        A[2 * i][7] = -u * y;
        A[2 * i][8] = u;
        A[2 * i + 1][3] = x;
        A[2 * i + 1][4] = y;
        A[2 * i + 1][5] = 1.0f;
        A[2 * i + 1][6] = -v * x;
        A[2 * i + 1][7] = -v * y;
        A[2 * i + 1][8] = v;
    }
    for (int col = 0; col < 8; col++)
    {
        int pivot = col;
        for (int row = col + 1; row < 8; row++)
        {
            if (fabsf(A[row][col]) > fabsf(A[pivot][col]))
                pivot = row;
        }
        if (fabsf(A[pivot][col]) < 1e-6f)
            return false;
        for (int k = col; k <= 8; k++)
        {
            float tmp = A[col][k];
            A[col][k] = A[pivot][k];
            A[pivot][k] = tmp;
        }
        float div = A[col][col];
        for (int k = col; k <= 8; k++)
            A[col][k] /= div;
        for (int row = 0; row < 8; row++)
        {
            if (row != col)
            {
                float factor = A[row][col];
                for (int k = col; k <= 8; k++)
                    A[row][k] -= factor * A[col][k];
            }
        }
    }
    for (int i = 0; i < 8; i++)
        h[i] = A[i][8];
    return true;
}
static void apply_homography(const float h[8], float x, float y, float *out_x, float *out_y)
{
    float w = h[6] * x + h[7] * y + 1.0f;
    if (fabsf(w) < 1e-6f)
        w = 1e-6f;
    *out_x = (h[0] * x + h[1] * y + h[2]) / w;
    *out_y = (h[3] * x + h[4] * y + h[5]) / w;
}
static Point2D prev_corners[4] = {0};
static bool has_corner_lock = false;
static bool sort_and_recover_corners(Point2D raw[4], Point2D ordered[4])
{
    Point2D valid_pts[4];
    int n = 0;
    for (int i = 0; i < 4; i++)
    {
        if (raw[i].valid)
            valid_pts[n++] = raw[i];
    }
    if (n < 3)
    {
        has_corner_lock = false;
        return false;
    }
    if (!has_corner_lock)
    {
        if (n < 4)
            return false;
        float cx = 0, cy = 0;
        for (int i = 0; i < 4; i++)
        {
            cx += valid_pts[i].x;
            cy += valid_pts[i].y;
        }
        cx /= 4.0f;
        cy /= 4.0f;
        for (int i = 0; i < 3; i++)
        {
            for (int j = i + 1; j < 4; j++)
            {
                float a1 = atan2f(valid_pts[i].y - cy, valid_pts[i].x - cx);
                float a2 = atan2f(valid_pts[j].y - cy, valid_pts[j].x - cx);
                if (a1 > a2)
                {
                    Point2D tmp = valid_pts[i];
                    valid_pts[i] = valid_pts[j];
                    valid_pts[j] = tmp;
                }
            }
        }
        for (int i = 0; i < 4; i++)
        {
            ordered[i] = valid_pts[i];
            prev_corners[i] = valid_pts[i];
        }
        has_corner_lock = true;
        return true;
    }
    for (int i = 0; i < 4; i++)
        ordered[i].valid = false;
    bool dot_used[4] = {false, false, false, false};
    for (int match = 0; match < n; match++)
    {
        float best_dist2 = 1e9f;
        int best_dot = -1;
        int best_slot = -1;
        for (int d = 0; d < n; d++)
        {
            if (dot_used[d])
                continue;
            for (int c = 0; c < 4; c++)
            {
                if (ordered[c].valid)
                    continue;
                float dx = valid_pts[d].x - prev_corners[c].x;
                float dy = valid_pts[d].y - prev_corners[c].y;
                float dist2 = dx * dx + dy * dy;
                if (dist2 < best_dist2)
                {
                    best_dist2 = dist2;
                    best_dot = d;
                    best_slot = c;
                }
            }
        }
        if (best_dot != -1 && best_slot != -1 && best_dist2 < (150.0f * 150.0f))
        {
            ordered[best_slot] = valid_pts[best_dot];
            ordered[best_slot].valid = true;
            dot_used[best_dot] = true;
        }
    }
    int missing = -1, count = 0;
    for (int i = 0; i < 4; i++)
    {
        if (ordered[i].valid)
            count++;
        else
            missing = i;
    }
    if (count < 3)
    {
        has_corner_lock = false;
        return false;
    }
    if (count == 3)
    {
        if (missing == 0)
        {
            ordered[0].x = ordered[1].x + ordered[3].x - ordered[2].x;
            ordered[0].y = ordered[1].y + ordered[3].y - ordered[2].y;
        }
        if (missing == 1)
        {
            ordered[1].x = ordered[0].x + ordered[2].x - ordered[3].x;
            ordered[1].y = ordered[0].y + ordered[2].y - ordered[3].y;
        }
        if (missing == 2)
        {
            ordered[2].x = ordered[1].x + ordered[3].x - ordered[0].x;
            ordered[2].y = ordered[1].y + ordered[3].y - ordered[0].y;
        }
        if (missing == 3)
        {
            ordered[3].x = ordered[0].x + ordered[2].x - ordered[1].x;
            ordered[3].y = ordered[0].y + ordered[2].y - ordered[1].y;
        }
        ordered[missing].valid = true;
    }
    for (int i = 0; i < 4; i++)
        prev_corners[i] = ordered[i];
    return true;
}
// --- Non-blocking 20 ms Software Debouncer ---
typedef struct
{
    gpio_num_t pin;
    bool stable_state;
    bool last_raw;
    int64_t last_change_ms;
} DebounceBtn_t;
static bool read_debounced(DebounceBtn_t *btn, int64_t now_ms)
{
    bool raw = (gpio_get_level(btn->pin) == 0);
    if (raw != btn->last_raw)
    {
        btn->last_raw = raw;
        btn->last_change_ms = now_ms;
    }
    else if ((now_ms - btn->last_change_ms) >= 20)
    {
        btn->stable_state = raw;
    }
    return btn->stable_state;
}
static void blink_calib_led(int count)
{
    for (int i = 0; i < count; i++)
    {
        gpio_set_direction(LED_MODE_PIN, GPIO_MODE_INPUT);
        vTaskDelay(pdMS_TO_TICKS(100));
        gpio_set_direction(LED_MODE_PIN, GPIO_MODE_OUTPUT);
        gpio_set_level(LED_MODE_PIN, 0);
        if (i < count - 1)
        {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}
// --- Hardware Init ---
static void init_gpio_ui(void)
{
    gpio_reset_pin(BTN_ACCEPT_PIN); // GPIO 20
    gpio_reset_pin(BTN_LEFT_PIN);   // GPIO 21
    gpio_reset_pin(LED_MODE_PIN);   // GPIO 8
    gpio_set_pull_mode(LED_MODE_PIN, GPIO_FLOATING);
    gpio_config_t btn_conf = {
        .pin_bit_mask = (1ULL << BTN_FIRE_PIN) | (1ULL << BTN_RELOAD_PIN) |
                        (1ULL << BTN_UP_PIN) | (1ULL << BTN_RIGHT_PIN) |
                        (1ULL << BTN_DOWN_PIN) | (1ULL << BTN_BACK_PIN) |
                        (1ULL << BTN_LEFT_PIN) | (1ULL << BTN_ACCEPT_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_conf));
    gpio_config_t led_conf = {
        .pin_bit_mask = (1ULL << LED_MODE_PIN),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&led_conf));
}
static void start_camera_clock(void)
{
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0, .duty_resolution = LEDC_TIMER_1_BIT, .freq_hz = 20000000, .clk_cfg = LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));
    ledc_channel_config_t ledc_channel = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .intr_type = LEDC_INTR_DISABLE, .gpio_num = CLK_PIN, .duty = 1, .hpoint = 0};
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
}
static void write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    i2c_master_transmit(dev_handle, buf, 2, 100);
    vTaskDelay(pdMS_TO_TICKS(10));
}
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }
    load_calib_nvs();
    init_gpio_ui();
    gpio_set_level(LED_MODE_PIN, 1); // Start in Play Mode (Play LED ON)
    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = ble_on_sync;
    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_dis_init();
    ble_gatts_count_cfg(gatt_svr_svcs);
    ble_gatts_add_svcs(gatt_svr_svcs);
    ble_svc_gap_device_name_set("C3-Gun");
    ble_store_config_init();
    nimble_port_freertos_init(nimble_host_task);
    start_camera_clock();
    vTaskDelay(pdMS_TO_TICKS(20));
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_PORT,
        .scl_io_num = SCL_PIN,
        .sda_io_num = SDA_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = IR_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle));
    write_reg(0x30, 0x01);
    write_reg(0x30, 0x08);
    write_reg(0x06, 0x90);
    write_reg(0x08, 0xC0);
    write_reg(0x1A, 0x40);
    write_reg(0x33, 0x03);
    write_reg(0x30, 0x08);
    vTaskDelay(pdMS_TO_TICKS(100));
    const Point2D canonical_quad[4] = {
        {0.0f, 0.0f, 0.0f, true},
        {1.777f, 0.0f, 0.0f, true},
        {1.777f, 1.0f, 0.0f, true},
        {0.0f, 1.0f, 0.0f, true}};
    const Point2D screen_corners[4] = {
        {0.0f, 0.0f, 0.0f, true},
        {1.0f, 0.0f, 0.0f, true},
        {1.0f, 1.0f, 0.0f, true},
        {0.0f, 1.0f, 0.0f, true}};
    uint8_t reg_addr = 0x36;
    uint8_t data[13] = {0};
    bool is_calib_mode = false;
    int64_t combo_hold_start_ms = 0;
    bool combo_triggered = false;
    int shot_counts[4] = {0, 0, 0, 0};
    float shot_sum_x[4] = {0}, shot_sum_y[4] = {0};
    bool prev_fire = false;
    uint8_t prev_keys[6] = {0};
    float smooth_x = 16384.0f, smooth_y = 16384.0f;
    float raw_aim_x = 0.5f, raw_aim_y = 0.5f;
    bool ir_tracking_valid = false;
    int print_divider = 0;
    DebounceBtn_t db_fire = {.pin = BTN_FIRE_PIN};
    DebounceBtn_t db_reload = {.pin = BTN_RELOAD_PIN};
    DebounceBtn_t db_up = {.pin = BTN_UP_PIN};
    DebounceBtn_t db_right = {.pin = BTN_RIGHT_PIN};
    DebounceBtn_t db_down = {.pin = BTN_DOWN_PIN};
    DebounceBtn_t db_back = {.pin = BTN_BACK_PIN};
    DebounceBtn_t db_accept = {.pin = BTN_ACCEPT_PIN};
    DebounceBtn_t db_left = {.pin = BTN_LEFT_PIN};
    while (1)
    {
        int64_t now_ms = esp_timer_get_time() / 1000;
        bool fire = read_debounced(&db_fire, now_ms);
        bool reload = read_debounced(&db_reload, now_ms);
        bool up = read_debounced(&db_up, now_ms);
        bool right = read_debounced(&db_right, now_ms);
        bool down = read_debounced(&db_down, now_ms);
        bool left = read_debounced(&db_left, now_ms);
        bool back = read_debounced(&db_back, now_ms);
        bool accept = read_debounced(&db_accept, now_ms);
        // 1. 3-Second Hold on (Reload + Accept + Fire) toggles Play <-> Calib Mode
        if (reload && accept && fire)
        {
            if (combo_hold_start_ms == 0)
            {
                combo_hold_start_ms = now_ms;
            }
            else if (!combo_triggered && (now_ms - combo_hold_start_ms >= HOLD_3SEC_MS))
            {
                combo_triggered = true;
                if (!is_calib_mode)
                {
                    is_calib_mode = true;
                    memset(shot_counts, 0, sizeof(shot_counts));
                    memset(shot_sum_x, 0, sizeof(shot_sum_x));
                    memset(shot_sum_y, 0, sizeof(shot_sum_y));
                    send_ble_mouse(0x00, (uint16_t)smooth_x, (uint16_t)smooth_y);
                    uint8_t empty_keys[6] = {0};
                    send_ble_keyboard(empty_keys);
                    memset(prev_keys, 0, sizeof(prev_keys));
                    gpio_set_direction(LED_MODE_PIN, GPIO_MODE_OUTPUT);
                    gpio_set_level(LED_MODE_PIN, 0);
                }
                else
                {
                    if (shot_counts[0] >= 1 && shot_counts[1] >= 1 &&
                        shot_counts[2] >= 1 && shot_counts[3] >= 1)
                    {
                        Point2D avg_src[4];
                        for (int c = 0; c < 4; c++)
                        {
                            avg_src[c].x = shot_sum_x[c] / (float)shot_counts[c];
                            avg_src[c].y = shot_sum_y[c] / (float)shot_counts[c];
                            avg_src[c].valid = true;
                        }
                        if (solve_homography(avg_src, screen_corners, calib_data.h))
                        {
                            save_calib_nvs();
                        }
                    }
                    is_calib_mode = false;
                    gpio_set_direction(LED_MODE_PIN, GPIO_MODE_OUTPUT);
                    gpio_set_level(LED_MODE_PIN, 1);
                }
            }
        }
        else
        {
            combo_hold_start_ms = 0;
            combo_triggered = false;
        }
        // 2. Read PixArt IR Camera Frame (screen-aligned X & Y: 0,0 = Top-Left)
        Point2D raw[4] = {0}, ordered[4] = {0};
        ir_tracking_valid = false;
        if (i2c_master_transmit(dev_handle, &reg_addr, 1, 50) == ESP_OK &&
            i2c_master_receive(dev_handle, data, sizeof(data), 50) == ESP_OK)
        {
            for (int i = 0; i < 4; i++)
            {
                int offset = (i * 3) + 1;
                int rx = data[offset] | ((data[offset + 2] & 0x30) << 4);
                int ry = data[offset + 1] | ((data[offset + 2] & 0xC0) << 2);
                bool is_valid = (rx < 1023 && ry < 768);
                raw[i].valid = is_valid;
                raw[i].x = is_valid ? ((float)rx) : 1023.0f;
                raw[i].y = is_valid ? (767.0f - (float)ry) : 767.0f;
                raw[i].s = is_valid ? 4.0f : 15.0f;
            }
            if (sort_and_recover_corners(raw, ordered))
            {
                float h_frame[8];
                if (solve_homography(ordered, canonical_quad, h_frame))
                {
                    apply_homography(h_frame, 512.0f, 384.0f, &raw_aim_x, &raw_aim_y);
                    ir_tracking_valid = true;
                }
            }
        }
        // 3. Mode Execution
        if (is_calib_mode)
        {
            bool fire_edge = (fire && !prev_fire);
            if (fire_edge && !(reload && accept))
            {
                int corner = -1;
                if (up && !right && !down && !left)
                    corner = 0; // Up + Fire    -> Top-Left
                if (right && !up && !down && !left)
                    corner = 1; // Right + Fire -> Top-Right
                if (down && !up && !right && !left)
                    corner = 2; // Down + Fire  -> Bottom-Right
                if (left && !up && !right && !down)
                    corner = 3; // Left + Fire  -> Bottom-Left
                if (corner != -1 && ir_tracking_valid && shot_counts[corner] < 1)
                {
                    shot_sum_x[corner] += raw_aim_x;
                    shot_sum_y[corner] += raw_aim_y;
                    shot_counts[corner]++;
                    blink_calib_led(3);
                }
            }
        }
        else
        {
            if (ir_tracking_valid)
            {
                float sx = raw_aim_x;
                float sy = raw_aim_y;
                if (calib_data.magic == CALIB_MAGIC)
                {
                    apply_homography(calib_data.h, raw_aim_x, raw_aim_y, &sx, &sy);
                }
                if (sx < 0.0f)
                    sx = 0.0f;
                if (sx > 1.0f)
                    sx = 1.0f;
                if (sy < 0.0f)
                    sy = 0.0f;
                if (sy > 1.0f)
                    sy = 1.0f;
                float target_x = sx * 32767.0f;
                float target_y = sy * 32767.0f;
                smooth_x = smooth_x * 0.25f + target_x * 0.75f;
                smooth_y = smooth_y * 0.25f + target_y * 0.75f;
            }
            // Mouse: Bit 0 = Fire (Left Click), Bit 1 = Reload (Right Click)
            uint8_t mouse_btns = (fire ? 0x01 : 0x00) | (reload ? 0x02 : 0x00);
            uint16_t out_x = (uint16_t)smooth_x;
            uint16_t out_y = (uint16_t)smooth_y;
            static uint16_t last_sent_x = 0, last_sent_y = 0;
            static uint8_t last_sent_btns = 0;
            if (mouse_btns != last_sent_btns ||
                abs((int)out_x - (int)last_sent_x) > 15 ||
                abs((int)out_y - (int)last_sent_y) > 15)
            {
                send_ble_mouse(mouse_btns, out_x, out_y);
                last_sent_x = out_x;
                last_sent_y = out_y;
                last_sent_btns = mouse_btns;
            }
            // Keyboard HID Usage Codes: Up=0x52, Down=0x51, Left=0x50, Right=0x4F, Enter=0x28, Esc=0x29
            uint8_t keys[6] = {0};
            int k = 0;
            if (up && k < 6)
                keys[k++] = 0x52;
            if (down && k < 6)
                keys[k++] = 0x51;
            if (left && k < 6)
                keys[k++] = 0x50;
            if (right && k < 6)
                keys[k++] = 0x4F;
            if (accept && k < 6)
                keys[k++] = 0x28;
            if (back && k < 6)
                keys[k++] = 0x29;
            if (memcmp(keys, prev_keys, sizeof(keys)) != 0)
            {
                send_ble_keyboard(keys);
                memcpy(prev_keys, keys, sizeof(keys));
            }
        }
        // 4. Unified Telemetry (BLE + USB Serial)
        uint8_t btn_mask = (fire ? (1 << 0) : 0) | (reload ? (1 << 1) : 0) |
                           (up ? (1 << 2) : 0) | (right ? (1 << 3) : 0) |
                           (down ? (1 << 4) : 0) | (left ? (1 << 5) : 0) |
                           (accept ? (1 << 6) : 0) | (back ? (1 << 7) : 0);
        uint8_t status_mask = ((shot_counts[0] > 0) ? (1 << 0) : 0) |
                              ((shot_counts[1] > 0) ? (1 << 1) : 0) |
                              ((shot_counts[2] > 0) ? (1 << 2) : 0) |
                              ((shot_counts[3] > 0) ? (1 << 3) : 0) |
                              (ir_tracking_valid ? (1 << 4) : 0);
        latest_telem.mode = is_calib_mode ? 1 : 0;
        latest_telem.buttons = btn_mask;
        latest_telem.status = status_mask;
        for (int i = 0; i < 4; i++)
        {
            latest_telem.ir_x[i] = raw[i].valid ? (uint16_t)raw[i].x : 1023;
            latest_telem.ir_y[i] = raw[i].valid ? (uint16_t)raw[i].y : 1023;
        }
        send_ble_telemetry(&latest_telem);
        if (++print_divider >= 2)
        {
            print_divider = 0;
            printf("STAT,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
                   latest_telem.mode,
                   latest_telem.buttons,
                   latest_telem.status,
                   latest_telem.ir_x[0], latest_telem.ir_y[0],
                   latest_telem.ir_x[1], latest_telem.ir_y[1],
                   latest_telem.ir_x[2], latest_telem.ir_y[2],
                   latest_telem.ir_x[3], latest_telem.ir_y[3]);
        }
        prev_fire = fire;
        vTaskDelay(pdMS_TO_TICKS(8));
    }
}