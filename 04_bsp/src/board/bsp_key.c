/**
 * @file bsp_key.c
 * @brief 电源按键实现
 */

#include "bsp_key.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "esp_err.h"

void key_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << BOARD_KEY_POWER_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
}

int key_power_level(void)
{
    return gpio_get_level(BOARD_KEY_POWER_GPIO);
}
