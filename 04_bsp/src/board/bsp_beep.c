#include "bsp_beep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "BEEP";

/* 静音总开关：0 = 完全不出声（不碰 LEDC，避免未初始化时报
 *      "requested frequency ... duty resolution 0 can not be achieved"）
 *   1 = 正常发声
 * 注意：静音时仍保留各函数的延时，开机流程时序不变 */
#define BEEP_ENABLE 0

/* 一拍时长(ms) */
#define BEAT_DURATION_MS 350
#define NOTE_GAP_MS 20
/* 音符表 */
typedef struct
{
    const char *name;
    double freq;
} Note_t;

static const Note_t NOTES[] = {
    {"C4", 262.0}, {"D4", 294.0}, {"E4", 330.0}, {"F4", 349.0}, {"G4", 392.0}, {"A4", 440.0}, {"B4", 494.0}, {"C5", 523.0}, {"REST", 0.0}};

/* 小星星旋律 */
typedef struct
{
    const char *note;
    double beats;
} Melody_t;

static const Melody_t TWINKLE[] = {
    {"C4", 0.5}, {"C4", 0.5}, {"G4", 0.5}, {"G4", 0.5}, {"A4", 0.5}, {"A4", 0.5}, {"G4", 1.0}, {"F4", 0.5}, {"F4", 0.5}, {"E4", 0.5}, {"E4", 0.5}, {"D4", 0.5}, {"D4", 0.5}, {"C4", 1.0}, {"REST", 0.5}};
#define TWINKLE_LEN (sizeof(TWINKLE) / sizeof(TWINKLE[0]))

static double note_freq(const char *name)
{
    for (size_t i = 0; i < sizeof(NOTES) / sizeof(NOTES[0]); i++)
    {
        if (strcmp(NOTES[i].name, name) == 0)
            return NOTES[i].freq;
    }
    return 0.0;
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
        .gpio_num = BEEP_GPIO,
        .speed_mode = BEEP_LEDC_MODE,
        .channel = BEEP_LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = BEEP_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));

    ESP_LOGI(TAG, "蜂鸣器初始化完成 (GPIO%d)", BEEP_GPIO);
}

void beep_deinit(void)
{
#if !BEEP_ENABLE
    return;
#endif

    ledc_set_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL, 0);
    ledc_update_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL);
    ledc_stop(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL, 0);
}

void beep_tone(double freq, int duration_ms)
{
#if !BEEP_ENABLE
    /* 静音：只保留时长，保证开机/关机流程的节奏不变 */
    (void)freq;
    if (duration_ms > 0)
        vTaskDelay(pdMS_TO_TICKS(duration_ms));
    return;
#endif

    if (duration_ms <= NOTE_GAP_MS)
    {
        /* 极短音符：只休止，不发声 */
        ledc_set_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL, 0);
        ledc_update_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL);
        vTaskDelay(pdMS_TO_TICKS(duration_ms));
        return;
    }

    /* 实际发声时长 = 拍长 − 断音间隙 */
    if (freq <= 0.0)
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
    vTaskDelay(pdMS_TO_TICKS(NOTE_GAP_MS));
}

void beep_play_twinkle(void)
{
    ESP_LOGI(TAG, "播放开机音乐：小星星");
    for (size_t i = 0; i < TWINKLE_LEN; i++)
    {
        double f = note_freq(TWINKLE[i].note);
        int ms = (int)(TWINKLE[i].beats * BEAT_DURATION_MS);
        beep_tone(f, ms);
    }
}

void beep_play_poweroff(void)
{
    ESP_LOGI(TAG, "播放关机提示音：滴滴滴滴滴");
    for (int i = 0; i < 5; i++)
    {
        beep_tone(1000.0, 150);
        vTaskDelay(pdMS_TO_TICKS(80));
    }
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

void beep_on(uint32_t freq)
{
#if !BEEP_ENABLE
    (void)freq;
    return;
#endif

    ledc_set_freq(BEEP_LEDC_MODE, BEEP_LEDC_TIMER, freq);
    ledc_set_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL, BEEP_DUTY_50PCT);
    ledc_update_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL);
}

void beep_off(void)
{
#if !BEEP_ENABLE
    return;
#endif

    ledc_set_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL, 0);
    ledc_update_duty(BEEP_LEDC_MODE, BEEP_LEDC_CHANNEL);
}