#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "CALIB_LED_BLINK";

// Complementary Mode LED Pin:
// - OUTPUT HIGH -> Play LED ON
// - OUTPUT LOW  -> Calib LED ON
// - INPUT (Hi-Z)-> Both LEDs OFF
#define LED_MODE_PIN GPIO_NUM_8

// Blink ONLY the Calib LED without turning on the Play LED
static void blink_calib_led(int count) {
    for (int i = 0; i < count; i++) {
        // 1. Turn Calib LED OFF (High-Z input -> Play LED stays OFF too)
        gpio_set_direction(LED_MODE_PIN, GPIO_MODE_INPUT);
        vTaskDelay(pdMS_TO_TICKS(120));

        // 2. Turn Calib LED ON (Output LOW)
        gpio_set_direction(LED_MODE_PIN, GPIO_MODE_OUTPUT);
        gpio_set_level(LED_MODE_PIN, 0);

        if (i < count - 1) {
            vTaskDelay(pdMS_TO_TICKS(120));
        }
    }
}

void app_main(void) {
    // Reset GPIO 8 and disable internal pull resistors so Hi-Z state is clean
    gpio_reset_pin(LED_MODE_PIN);
    gpio_set_pull_mode(LED_MODE_PIN, GPIO_FLOATING);

    // Start in Calib Mode (Calib LED solid ON)
    gpio_set_direction(LED_MODE_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(LED_MODE_PIN, 0);
    ESP_LOGI(TAG, "Calib LED ON (Play LED OFF). Testing blink patterns...");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1500));
        ESP_LOGI(TAG, "Blinking Calib LED 1 times (Corner Complete feedback)");
        blink_calib_led(1);
        vTaskDelay(pdMS_TO_TICKS(1500));
        ESP_LOGI(TAG, "Blinking Calib LED 2 times (Corner Complete feedback)");
        blink_calib_led(2);
        vTaskDelay(pdMS_TO_TICKS(1500));
        ESP_LOGI(TAG, "Blinking Calib LED 3 times (Corner Complete feedback)");
        blink_calib_led(3);
        vTaskDelay(pdMS_TO_TICKS(1500));
        ESP_LOGI(TAG, "Blinking Calib LED 4 times (Corner Complete feedback)");
        blink_calib_led(4);
    }
}
