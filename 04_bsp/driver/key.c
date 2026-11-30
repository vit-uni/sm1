#include "key.h"
#include "driver/gpio.h"
#include "esp_log.h"

/* 按键状态机 */
typedef struct
{
    gpio_num_t gpio;
    uint8_t last_level; // 上一次电平
    bool pressed_flag;  // 单次触发标志
} key_t;

static key_t keys[3];

static void key_init_gpio(gpio_num_t gpio)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&io);
}

void key_init(void)
{
    key_init_gpio(KEY_POWER_GPIO);
    key_init_gpio(KEY_LED_GPIO);
    key_init_gpio(KEY_RGB_GPIO);

    keys[0].gpio = KEY_POWER_GPIO;
    keys[0].last_level = 1;
    keys[0].pressed_flag = false;

    keys[1].gpio = KEY_LED_GPIO;
    keys[1].last_level = 1;
    keys[1].pressed_flag = false;

    keys[2].gpio = KEY_RGB_GPIO;
    keys[2].last_level = 1;
    keys[2].pressed_flag = false;
}

/* 内部：非阻塞按键扫描 */
static bool key_scan(key_t *key)
{
    uint8_t now = gpio_get_level(key->gpio);
    // 只在电平变化时打印，避免刷屏
    if (now != key->last_level)
    {
        ESP_LOGI("KEY", "GPIO%d level=%d", key->gpio, now);
    }
    /* 下降沿：1 → 0（刚按下） */
    if (key->last_level == 1 && now == 0)
    {
        key->pressed_flag = true;
    }

    key->last_level = now;
    return key->pressed_flag;
}

/* 取走“按下事件”，自动清除标志 */
static bool key_consume(key_t *key)
{
    if (key->pressed_flag)
    {
        key->pressed_flag = false;
        return true;
    }
    return false;
}

bool key_power_pressed(void)
{
    key_scan(&keys[0]);
    return key_consume(&keys[0]);
}

bool key_led_pressed(void)
{
    key_scan(&keys[1]);
    return key_consume(&keys[1]);
}

bool key_rgb_pressed(void)
{
    key_scan(&keys[2]);
    return key_consume(&keys[2]);
}
