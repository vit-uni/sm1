/**
 * @file bsp_beep.c
 * @brief 蜂鸣器实现（LEDC PWM 驱动）
 */

#include "bsp_beep.h"
#include "board_pins.h"

#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#undef TAG
#define TAG "BEEP"

/* 静音总开关：0 = 完全不出声（不初始化 LEDC），1 = 正常发声。
 * 静音时仍保留各函数的延时，保证开机/关机流程时序不变。 */
#define BEEP_ENABLE 0

#define BEEP_LEDC_TIMER    LEDC_TIMER_1
#define BEEP_LEDC_CHANNEL  LEDC_CHANNEL_1
#define BEEP_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define BEEP_LEDC_DUTY_RES LEDC_TIMER_10_BIT
#define BEEP_DUTY_50PCT    800
#define BEEP_NOTE_GAP_MS   20

static void beep_tone(double freq, int duration_ms)
{
#if !BEEP_ENABLE
    (void)freq;
    if (duration_ms > 0)
        vTaskDelay(pdMS_TO_TICKS(duration_ms));
    return;
#endif

    if (duration_ms <= BEEP_NOTE_GAP_MS || freq <= 0.0)
    {
        ledc_set_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL, 0);
        ledc_update_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL);
        vTaskDelay(pdMS_TO_TICKS(duration_ms));
        return;
    }

    ledc_set_freq(BEEP_LEDC_MODE, BEEP_LEDC_TIMER, (uint32_t)freq);
    ledc_set_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL, BEEP_DUTY_50PCT);
    ledc_update_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL);
    vTaskDelay(pdMS_TO_TICKS(duration_ms));

    ledc_set_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL, 0);
    ledc_update_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL);
    vTaskDelay(pdMS_TO_TICKS(BEEP_NOTE_GAP_MS));
}

void beep_init(void)
{
#if !BEEP_ENABLE
    ESP_LOGI(TAG, "蜂鸣器已静音 (BEEP_ENABLE=0)，跳过 LEDC 初始化");
    return;
#endif

    ledc_timer_config_t timer_cfg = {
        .speed_mode = BEEP_LEDC_MODE,
        .timer_num = BEEP_LEDC_TIMER,
        .duty_resolution = BEEP_LEDC_DUTY_RES,
        .freq_hz = 1000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t ch_cfg = {
        .gpio_num = BOARD_BEEP_GPIO,
        .speed_mode = BEEP_LEDC_MODE,
        .channel = BEEP_LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = BEEP_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));

    ESP_LOGI(TAG, "蜂鸣器初始化完成 (GPIO%d)", (int)BOARD_BEEP_GPIO);
}

void beep_play_boot(void)
{
    ESP_LOGI(TAG, "播放开机提示音：嘀嘀嘀嘀嘀嘀");
    for (int i = 0; i < 6; i++)
    {
        beep_tone(1200.0, 120);
        vTaskDelay(pdMS_TO_TICKS(120));
    }
}

void beep_off(void)
{
#if !BEEP_ENABLE
    return;
#endif

    ledc_set_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL, 0);
    ledc_update_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL);
}
