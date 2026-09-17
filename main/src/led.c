#include "led.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "LED";

/* 亮度档位：0%, 25%, 50%, 75%, 100% */
static const uint8_t brightness_levels[] = {0, 25, 50, 75, 100};
static uint8_t brightness_idx = 0;

void led_init(void)
{
    /* 配置 LEDC 定时器 */
    ledc_timer_config_t timer_cfg = {
        .duty_resolution = LED_PWM_RES,
        .freq_hz         = LED_PWM_FREQ,
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .timer_num       = LEDC_TIMER,
    };
    ledc_timer_config(&timer_cfg);

    /* 配置 LEDC 通道 */
    ledc_channel_config_t ch_cfg = {
        .channel    = LEDC_CHANNEL,
        .duty       = 0,
        .gpio_num   = LED_GPIO_PIN,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel  = LEDC_TIMER,
    };
    ledc_channel_config(&ch_cfg);

    ESP_LOGI(TAG, "LED PWM init OK, GPIO=%d", LED_GPIO_PIN);
}

void led_on(void)
{
    led_set_brightness(100);
}

void led_off(void)
{
    led_set_brightness(0);
}

void led_set_brightness(uint8_t duty_percent)
{
    if (duty_percent > 100) duty_percent = 100;
    uint32_t duty = (duty_percent * 255) / 100;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL);
}

void led_next_brightness(void)
{
    brightness_idx = (brightness_idx + 1) % 5;
    led_set_brightness(brightness_levels[brightness_idx]);
    ESP_LOGI(TAG, "LED brightness: %d%%", brightness_levels[brightness_idx]);
}

bool led_is_on(void)
{
    return brightness_idx != 0;
}