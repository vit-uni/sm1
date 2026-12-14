#include "bsp_key.h"
#include "driver/gpio.h"
#include "esp_log.h"

/* 按键状态机（唯一按键） */
typedef struct
{
    gpio_num_t gpio;
    uint8_t last_level; // 上一次电平
    bool pressed_flag;  // 单次触发标志
} key_t;

static key_t key;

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

    key.gpio = KEY_POWER_GPIO;
    key.last_level = 1;
    key.pressed_flag = false;
}

/* 内部：非阻塞按键扫描 */
static bool key_scan(key_t *k)
{
    uint8_t now = gpio_get_level(k->gpio);
    if (now != k->last_level)
    {
        ESP_LOGI("KEY", "GPIO%d level=%d", k->gpio, now);
    }
    /* 下降沿：1 → 0（刚按下） */
    if (k->last_level == 1 && now == 0)
    {
        k->pressed_flag = true;
    }

    k->last_level = now;
    return k->pressed_flag;
}

/* 取走“按下事件”，自动清除标志 */
static bool key_consume(key_t *k)
{
    if (k->pressed_flag)
    {
        k->pressed_flag = false;
        return true;
    }
    return false;
}

bool key_power_pressed(void)
{
    key_scan(&key);
    return key_consume(&key);
}

int key_power_level(void)
{
    return gpio_get_level(KEY_POWER_GPIO);
}
