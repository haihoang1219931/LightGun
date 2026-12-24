#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "PIXART_IR";

// 6-Wire ESP32-S3 Pinout
#define SDA_PIN     GPIO_NUM_8   // Connect 6.78k pull-up to 3V3
#define SCL_PIN     GPIO_NUM_9   // Connect 6.78k pull-up to 3V3
#define CLK_PIN     GPIO_NUM_4   // 20 MHz external clock output
#define RST_PIN     GPIO_NUM_5   // Active-low hardware reset

#define I2C_PORT    I2C_NUM_0
#define I2C_FREQ_HZ 100000
#define IR_ADDR     0x58

static i2c_master_bus_handle_t bus_handle = NULL;
static i2c_master_dev_handle_t dev_handle = NULL;

static void start_camera_clock(void) {
    ledc_timer_config_t ledc_timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .timer_num       = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_1_BIT,
        .freq_hz         = 20000000, // 20 MHz
        .clk_cfg         = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    ledc_channel_config_t ledc_channel = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .intr_type  = LEDC_INTR_DISABLE,
        .gpio_num   = CLK_PIN,
        .duty       = 1,
        .hpoint     = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
}

static void reset_camera(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << RST_PIN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    gpio_set_level(RST_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(RST_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
}

static void write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    esp_err_t ret = i2c_master_transmit(dev_handle, buf, sizeof(buf), 100);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Write 0x%02X -> 0x%02X failed (%s)", reg, val, esp_err_to_name(ret));
    }
    vTaskDelay(pdMS_TO_TICKS(10));
}

static void init_pixart_extended(void) {
    // Official PixArt initialization (Level 3 sensitivity, Extended Mode)
    write_reg(0x30, 0x01);
    write_reg(0x30, 0x08);
    write_reg(0x06, 0x90); // Sensitivity block 1
    write_reg(0x08, 0xC0); // Sensitivity block 2
    write_reg(0x1A, 0x40); // Sensitivity block 3
    write_reg(0x33, 0x03); // Extended Mode (4 bytes per dot = 16 bytes total)
    write_reg(0x30, 0x08);
    vTaskDelay(pdMS_TO_TICKS(100));
}

void app_main(void) {
    ESP_LOGI(TAG, "--- Genuine PixArt Wii IR Camera (Extended Mode) ---");

    start_camera_clock();
    vTaskDelay(pdMS_TO_TICKS(10));
    reset_camera();

    i2c_master_bus_config_t bus_config = {
        .clk_source                   = I2C_CLK_SRC_DEFAULT,
        .i2c_port                     = I2C_PORT,
        .scl_io_num                   = SCL_PIN,
        .sda_io_num                   = SDA_PIN,
        .glitch_ignore_cnt            = 7,
        .flags.enable_internal_pullup = false,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = IR_ADDR,
        .scl_speed_hz    = I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle));

    init_pixart_extended();
    ESP_LOGI(TAG, "Ready! Point an IR LED, Wii Sensor Bar, or TV remote at the lens.");

        uint8_t reg_addr = 0x36; // Must send 0x36 to trigger frame readout
    uint8_t data[17] = {0};  // Byte 0 is 0x00 header; bytes 1..16 are the 4 IR dots

    while (1) {
        if (i2c_master_transmit(dev_handle, &reg_addr, 1, 100) == ESP_OK &&
            i2c_master_receive(dev_handle, data, sizeof(data), 100) == ESP_OK) {

            int x[4], y[4], s[4];
            for (int i = 0; i < 4; i++) {
                int offset = (i * 4) + 1; // Skip data[0] header byte!
                x[i] = data[offset] | ((data[offset + 2] & 0x30) << 4);
                y[i] = data[offset + 1] | ((data[offset + 2] & 0xC0) << 2);
                s[i] = data[offset + 2] & 0x0F;
            }

            // Print CSV line for PC visualizer (~60 FPS)
            printf("IR,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
                   x[0], y[0], s[0],
                   x[1], y[1], s[1],
                   x[2], y[2], s[2],
                   x[3], y[3], s[3]);
        }

        vTaskDelay(pdMS_TO_TICKS(16)); // ~60 FPS
    }

}
