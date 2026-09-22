#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define LED_GPIO_PIN GPIO_NUM_3

/* PWM 配置 */
#define LEDC_TIMER LEDC_TIMER_2
#define LEDC_CHANNEL LEDC_CHANNEL_2
#define LED_PWM_FREQ 5000
#define LED_PWM_RES LEDC_TIMER_8_BIT // 0~255

    void led_init(void);
    void led_on(void);
    void led_off(void);
    void led_set_brightness(uint8_t duty_percent); // 0~100
    void led_next_brightness(void);                // 按键切换档位
    bool led_is_on(void);

#ifdef __cplusplus
}
#endif