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

// NimBLE Stack for Wireless BLE HID Mouse
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "services/dis/ble_svc_dis.h"

static const char *TAG = "LIGHTGUN_C3";

// --- ESP32-C3 SuperMini 13-GPIO Pinout (Camera RST tied to 3V3) ---
#define SDA_PIN GPIO_NUM_4 // + 6.78k pull-up to 3V3
#define SCL_PIN GPIO_NUM_5 // + 6.78k pull-up to 3V3
#define CLK_PIN GPIO_NUM_6 // 20 MHz clock output

#define BTN_FIRE_PIN GPIO_NUM_9 // Active-low to GND
#define BTN_A_PIN GPIO_NUM_1    // Active-low to GND
#define BTN_B_PIN GPIO_NUM_2    // Active-low to GND
#define BTN_X_PIN GPIO_NUM_8    // Active-low to GND
#define BTN_Y_PIN GPIO_NUM_7    // Active-low to GND

// Complementary Mode LED pin: HIGH = Play LED ON, LOW = Calib LED ON
    #define LED_MODE_PIN GPIO_NUM_3

// 4 Corner Target LEDs (Active-High)
#define LED_TL_PIN GPIO_NUM_0  // Top-Left
#define LED_TR_PIN GPIO_NUM_10 // Top-Right
#define LED_BR_PIN GPIO_NUM_20 // Bottom-Right
#define LED_BL_PIN GPIO_NUM_21 // Bottom-Left

#define I2C_PORT I2C_NUM_0
#define I2C_FREQ_HZ 100000
#define IR_ADDR 0x58
#define CALIB_MAGIC 0xCAFE5678
#define HOLD_3SEC_MS 3000

typedef struct
{
    float x, y;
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

// --- BLE HID Absolute Mouse Service & Report Descriptor ---
static uint16_t hid_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t hid_report_val_handle;
static bool hid_notify_enabled = false;
static uint8_t own_addr_type;

static const uint8_t hid_report_map[] = {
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
    0x95, 0x03,       //     Report Count (3)
    0x75, 0x01,       //     Report Size (1)
    0x81, 0x02,       //     Input (Data, Variable, Absolute)
    0x95, 0x01,       //     Report Count (1)
    0x75, 0x05,       //     Report Size (5)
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
    0xC0              // End Collection
};

static const uint8_t hid_info_val[] = {0x11, 0x01, 0x00, 0x03}; // HID v1.11, Normally Connectable
static const uint8_t hid_report_ref[] = {0x01, 0x01};           // Report ID 1, Input Report
static uint8_t hid_protocol_mode = 1;                           // Report Protocol

static int hid_chr_access_cb(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uint16_t uuid16 = ble_uuid_u16(ctxt->chr->uuid);
    switch (uuid16)
    {
    case 0x2A4A: // HID Information
        return os_mbuf_append(ctxt->om, hid_info_val, sizeof(hid_info_val)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    case 0x2A4B: // Report Map
        return os_mbuf_append(ctxt->om, hid_report_map, sizeof(hid_report_map)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    case 0x2A4E: // Protocol Mode
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
        {
            return os_mbuf_append(ctxt->om, &hid_protocol_mode, 1) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        return 0;
    case 0x2A4D: // Report
    case 0x2A4C: // Control Point
        return 0;
    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

static int hid_dsc_access_cb(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    return os_mbuf_append(ctxt->om, hid_report_ref, sizeof(hid_report_ref)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    {.type = BLE_GATT_SVC_TYPE_PRIMARY,
     .uuid = BLE_UUID16_DECLARE(0x1812), // Human Interface Device Service
     .characteristics = (struct ble_gatt_chr_def[]){
         {
             .uuid = BLE_UUID16_DECLARE(0x2A4A), // HID Info
             .access_cb = hid_chr_access_cb,
             .flags = BLE_GATT_CHR_F_READ,
         },
         {
             .uuid = BLE_UUID16_DECLARE(0x2A4B), // Report Map
             .access_cb = hid_chr_access_cb,
             .flags = BLE_GATT_CHR_F_READ,
         },
         {
             .uuid = BLE_UUID16_DECLARE(0x2A4E), // Protocol Mode
             .access_cb = hid_chr_access_cb,
             .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE_NO_RSP,
         },
         {
             .uuid = BLE_UUID16_DECLARE(0x2A4C), // HID Control Point
             .access_cb = hid_chr_access_cb,
             .flags = BLE_GATT_CHR_F_WRITE_NO_RSP,
         },
         {.uuid = BLE_UUID16_DECLARE(0x2A4D), // Input Report
          .access_cb = hid_chr_access_cb,
          .val_handle = &hid_report_val_handle,
          .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_READ_ENC,
          .descriptors = (struct ble_gatt_dsc_def[]){
              {
                  .uuid = BLE_UUID16_DECLARE(0x2908), // Report Reference
                  .att_flags = BLE_ATT_F_READ,
                  .access_cb = hid_dsc_access_cb,
              },
              {0}}},
         {0}}},
    {0}};

typedef struct __attribute__((packed))
{
    uint8_t buttons;
    uint16_t x;
    uint16_t y;
} ble_abs_mouse_report_t;

static void send_ble_mouse(uint8_t buttons, uint16_t x, uint16_t y)
{
    if (hid_conn_handle == BLE_HS_CONN_HANDLE_NONE || !hid_notify_enabled)
        return;
    ble_abs_mouse_report_t rep = {.buttons = buttons, .x = x, .y = y};
    struct os_mbuf *om = ble_hs_mbuf_from_flat(&rep, sizeof(rep));
    if (om)
    {
        ble_gatts_notify_custom(hid_conn_handle, hid_report_val_handle, om);
    }
}

static void ble_app_advertise(void);

static int ble_gap_event_cb(struct ble_gap_event *event, void *arg)
{
    switch (event->type)
    {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0)
        {
            hid_conn_handle = event->connect.conn_handle;
            ble_gap_security_initiate(hid_conn_handle);
        }
        else
        {
            ble_app_advertise();
        }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        hid_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        hid_notify_enabled = false;
        ble_app_advertise();
        return 0;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == hid_report_val_handle)
        {
            hid_notify_enabled = event->subscribe.cur_notify;
        }
        return 0;
    case BLE_GAP_EVENT_ENC_CHANGE:
        return 0;
    default:
        return 0;
    }
}

static void ble_app_advertise(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.appearance = 0x03C2; // HID Mouse Appearance
    fields.appearance_is_present = 1;
    fields.uuids16 = (ble_uuid16_t[]){BLE_UUID16_INIT(0x1812)};
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;
    const char *name = "ESP32-C3 LightGun";
    fields.name = (uint8_t *)name;
    fields.name_len = strlen(name);
    fields.name_is_complete = 1;
    ble_gap_adv_set_fields(&fields);

    struct ble_gap_adv_params adv_params = {0};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &adv_params, ble_gap_event_cb, NULL);
}

static void ble_on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &own_addr_type);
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
    if (nvs_open("lightgun", NVS_READWRITE, &handle) == ESP_OK)
    {
        calib_data.magic = CALIB_MAGIC;
        nvs_set_blob(handle, "homography", &calib_data, sizeof(CalibMatrix_t));
        nvs_commit(handle);
        nvs_close(handle);
        ESP_LOGI(TAG, "Calibration saved permanently to NVS Flash!");
    }
}

static bool load_calib_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open("lightgun", NVS_READONLY, &handle) != ESP_OK)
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
        A[2*i][0] = x;
        A[2*i][1] = y;
        A[2*i][2] = 1.0f;
        A[2*i][6] = -u * x;
        A[2*i][7] = -u * y;
        A[2*i][8] = u;
        A[2*i + 1][3] = x;
        A[2*i + 1][4] = y;
        A[2*i + 1][5] = 1.0f;
        A[2*i + 1][6] = -v * x;
        A[2*i + 1][7] = -v * y;
        A[2*i + 1][8] = v;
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
        return false;
    float cx = 0, cy = 0;
    for (int i = 0; i < n; i++)
    {
        cx += valid_pts[i].x;
        cy += valid_pts[i].y;
    }
    cx /= n;
    cy /= n;
    for (int i = 0; i < n - 1; i++)
    {
        for (int j = i + 1; j < n; j++)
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
    if (n == 4)
    {
        for (int i = 0; i < 4; i++)
            ordered[i] = valid_pts[i];
        return true;
    }
    for (int i = 0; i < 4; i++)
        ordered[i].valid = false;
    for (int i = 0; i < 3; i++)
    {
        int slot = 0;
        if (valid_pts[i].x >= cx && valid_pts[i].y < cy)
            slot = 1; // TR
        if (valid_pts[i].x >= cx && valid_pts[i].y >= cy)
            slot = 2; // BR
        if (valid_pts[i].x < cx && valid_pts[i].y >= cy)
            slot = 3; // BL
        ordered[slot] = valid_pts[i];
    }
    int missing = -1, count = 0;
    for (int i = 0; i < 4; i++)
    {
        if (ordered[i].valid)
            count++;
        else
            missing = i;
    }
    if (count != 3)
        return false;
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
    return true;
}
// --- GPIO & Camera Init ---
static void init_gpio_ui(void)
{
    // 5 Buttons with internal pull-ups
    gpio_config_t btn_conf = {
        .pin_bit_mask = (1ULL << BTN_FIRE_PIN) | (1ULL << BTN_A_PIN) |
                        (1ULL << BTN_B_PIN) | (1ULL << BTN_X_PIN) | (1ULL << BTN_Y_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_conf));
    // Reset GPIO 9, 20, 21 from UART/JTAG functions to standard GPIO outputs
    gpio_reset_pin(LED_MODE_PIN);
    gpio_reset_pin(LED_TL_PIN);
    gpio_reset_pin(LED_TR_PIN);
    gpio_reset_pin(LED_BR_PIN);
    gpio_reset_pin(LED_BL_PIN);
    gpio_config_t led_conf = {
        .pin_bit_mask = (1ULL << LED_MODE_PIN) | (1ULL << LED_TL_PIN) |
                        (1ULL << LED_TR_PIN) | (1ULL << LED_BR_PIN) | (1ULL << LED_BL_PIN),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&led_conf));
}
// Single-GPIO complementary LED control: HIGH = Play LED ON, LOW = Calib LED ON
static void set_mode_led(bool is_calib)
{
    gpio_set_level(LED_MODE_PIN, is_calib ? 0 : 1);
}
static void set_target_leds(bool tl, bool tr, bool br, bool bl)
{
    gpio_set_level(LED_TL_PIN, tl ? 1 : 0);
    gpio_set_level(LED_TR_PIN, tr ? 1 : 0);
    gpio_set_level(LED_BR_PIN, br ? 1 : 0);
    gpio_set_level(LED_BL_PIN, bl ? 1 : 0);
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
    bool has_saved_calib = load_calib_nvs();
    init_gpio_ui();
    set_mode_led(false); // Start in Play Mode (GPIO 8 = HIGH -> Play LED ON)
    set_target_leds(has_saved_calib, has_saved_calib, has_saved_calib, has_saved_calib);
    // Initialize NimBLE Wireless HID Mouse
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
    ble_svc_gap_device_name_set("ESP32-C3 LightGun");
    nimble_port_freertos_init(nimble_host_task);
    // Start 20 MHz clock & I2C for PixArt Camera (RST tied to 3V3)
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
    write_reg(0x06, 0x90); // Sensitivity block 1
    write_reg(0x08, 0xC0); // Sensitivity block 2
    write_reg(0x1A, 0x40); // Sensitivity block 3
    write_reg(0x33, 0x03);
    write_reg(0x30, 0x08);
    vTaskDelay(pdMS_TO_TICKS(100));
    const Point2D canonical_quad[4] = {{0.0f, 0.0f, true}, {1.0f, 0.0f, true}, {1.0f, 1.0f, true}, {0.0f, 1.0f, true}};
    const Point2D screen_corners[4] = {{0.0f, 0.0f, true}, {1.0f, 0.0f, true}, {1.0f, 1.0f, true}, {0.0f, 1.0f, true}};

    uint8_t reg_addr = 0x36;
    uint8_t data[13] = {0};
    bool is_calib_mode = false;
    int64_t combo_hold_start_ms = 0;
    bool combo_triggered = false;
    int shot_counts[4] = {0, 0, 0, 0};
    float shot_sum_x[4] = {0}, shot_sum_y[4] = {0};
    bool prev_fire = false;
    float smooth_x = 16384.0f, smooth_y = 16384.0f;
    float raw_aim_x = 0.5f, raw_aim_y = 0.5f;
    bool ir_tracking_valid = false;
    while (1)
    {
        int64_t now_ms = esp_timer_get_time() / 1000;
        bool fire = (gpio_get_level(BTN_FIRE_PIN) == 0);
        bool btnA = (gpio_get_level(BTN_A_PIN) == 0);
        bool btnB = (gpio_get_level(BTN_B_PIN) == 0);
        bool btnX = (gpio_get_level(BTN_X_PIN) == 0);
        bool btnY = (gpio_get_level(BTN_Y_PIN) == 0);
        // 1. 3-Second Hold on (A + B + Fire) toggles Play <-> Calib Mode
        if (btnA && btnB && fire)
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
                    set_mode_led(true); // GPIO 8 = LOW -> Calib LED ON
                    set_target_leds(false, false, false, false);
                    ESP_LOGI(TAG, "Entered CALIB MODE");
                }
                else
                {
                    if (shot_counts[0] >= 3 && shot_counts[1] >= 3 &&
                        shot_counts[2] >= 3 && shot_counts[3] >= 3)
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
                    set_mode_led(false); // GPIO 8 = HIGH -> Play LED ON
                    ESP_LOGI(TAG, "Returned to PLAY MODE");
                }
            }
        }
        else
        {
            combo_hold_start_ms = 0;
            combo_triggered = false;
        }
        // 2. Read PixArt IR Camera Frame
        ir_tracking_valid = false;
        if (i2c_master_transmit(dev_handle, &reg_addr, 1, 50) == ESP_OK &&
            i2c_master_receive(dev_handle, data, sizeof(data), 50) == ESP_OK)
        {
            Point2D raw[4], ordered[4];
            int x[4], y[4], s[4];
            for (int i = 0; i < 4; i++) {
                int offset = (i * 3) + 1; // 3 bytes per dot, skipping data[0]!
                x[i] = data[offset] | ((data[offset + 2] & 0x30) << 4);
                y[i] = data[offset + 1] | ((data[offset + 2] & 0xC0) << 2);
                s[i] = (x[i] < 1023 && y[i] < 768) ? 4 : 15; // Fixed display radius (3-byte mode has no size byte)
                raw[i].valid = (s[i] < 15);
                raw[i].x = 1.0f - ((float)x[i] / 1023.0f);
                raw[i].y = (float)y[i] / 767.0f;
            }

            printf("IR,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
                   x[0], y[0], s[0],
                   x[1], y[1], s[1],
                   x[2], y[2], s[2],
                   x[3], y[3], s[3]);
            if (sort_and_recover_corners(raw, ordered))
            {
                float h_frame[8];
                if (solve_homography(ordered, canonical_quad, h_frame))
                {
                    apply_homography(h_frame, 0.5f, 0.5f, &raw_aim_x, &raw_aim_y);
                    ir_tracking_valid = true;
                }
            }
        }
        // 3. Mode Execution
        if (is_calib_mode)
        {
            bool fire_edge = (fire && !prev_fire);
            if (fire_edge && !(btnA && btnB) && ir_tracking_valid)
            {
                int corner = -1;
                if (btnA && !btnB && !btnX && !btnY)
                    corner = 0; // A+Fire -> Top-Left
                if (btnB && !btnA && !btnX && !btnY)
                    corner = 1; // B+Fire -> Top-Right
                if (btnX && !btnA && !btnB && !btnY)
                    corner = 2; // X+Fire -> Bottom-Right
                if (btnY && !btnA && !btnB && !btnX)
                    corner = 3; // Y+Fire -> Bottom-Left
                if (corner != -1 && shot_counts[corner] < 3)
                {
                    shot_sum_x[corner] += raw_aim_x;
                    shot_sum_y[corner] += raw_aim_y;
                    shot_counts[corner]++;
                    ESP_LOGI(TAG, "Corner %d shot %d/3 recorded", corner, shot_counts[corner]);
                    // Brief blink on Calib LED for shot confirmation
                    gpio_set_level(LED_MODE_PIN, 1);
                    vTaskDelay(pdMS_TO_TICKS(40));
                    gpio_set_level(LED_MODE_PIN, 0);
                    set_target_leds(shot_counts[0] >= 3, shot_counts[1] >= 3,
                                    shot_counts[2] >= 3, shot_counts[3] >= 3);
                }
            }
        }
        else
        {
            if (ir_tracking_valid)
            {
                float sx = raw_aim_x, sy = raw_aim_y;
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
                smooth_x = smooth_x * 0.65f + (sx * 32767.0f) * 0.35f;
                smooth_y = smooth_y * 0.65f + (sy * 32767.0f) * 0.35f;
            }
            uint8_t mouse_btns = (fire ? 0x01 : 0x00) | (btnA ? 0x02 : 0x00) | (btnB ? 0x04 : 0x00);
            send_ble_mouse(mouse_btns, (uint16_t)smooth_x, (uint16_t)smooth_y);
        }
        prev_fire = fire;
        vTaskDelay(pdMS_TO_TICKS(8)); // ~125 Hz polling rate
    }
}