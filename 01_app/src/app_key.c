#include "app_key.h"
#include "common.h"
#include "key.h"
#include "beep.h"
#include "ws2812.h"
#include "ir_safety.h"
#include "motor.h"
#include "motor_boost.h"
#include "motion_mode.h"
#include "test.h"

#undef TAG
#define TAG "APP_KEY"

/* ===== 灯色定义 ===== */
#define C_SKY_R 0      /* 天蓝 */
#define C_SKY_G 180
#define C_SKY_B 255

#define C_GREEN_R 0    /* 青绿 */
#define C_GREEN_G 255
#define C_GREEN_B 180

#define C_RED_R 255    /* 红 */
#define C_RED_G 0
#define C_RED_B 0

/* ===== 时长 ===== */
#define LONG_PRESS_MS 2000   /* 长按 2S */
#define BOOT_HOLD_MS  4000   /* 开机：6 灯天蓝保持 4S */
#define SHUTDOWN_MS   3000   /* 关机：6 灯红保持 3S */

/* 红外报警开关：1 = 开机状态下红外触发时 6 灯红 + 蜂鸣长响 */
#define IR_ALARM_ENABLE 1

/* ===== 电源状态机 ===== */
typedef enum
{
    PWR_OFF = 0,  /* 关机待机：灯全灭 */
    PWR_BOOTING,  /* 开机中：蜂鸣嘀嘀 + 6 灯天蓝 4S */
    PWR_ON,       /* 开机：3 灯青绿 */
    PWR_SHUTDOWN, /* 关机中：6 灯红 3S */
} power_state_t;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* 按键持续按住 hold_ms 毫秒；中途松开返回 false */
static bool key_hold(uint32_t hold_ms)
{
    uint32_t t0 = now_ms();
    while (now_ms() - t0 < hold_ms)
    {
        if (key_power_level() != 0) /* 松开 */
            return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return true;
}

/* 等待按键松开（5s 超时防卡死） */
static void key_wait_release(void)
{
    uint32_t t0 = now_ms();
    while (key_power_level() == 0 && now_ms() - t0 < 5000)
    {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* 3 颗青绿灯（开机完成状态） */
static void led_show_on(void)
{
    ws2812_set_all(0, 0, 0);
    ws2812_set_pixel(0, C_GREEN_R, C_GREEN_G, C_GREEN_B);
    ws2812_set_pixel(1, C_GREEN_R, C_GREEN_G, C_GREEN_B);
    ws2812_set_pixel(2, C_GREEN_R, C_GREEN_G, C_GREEN_B);
    ws2812_refresh();
}

void app_key_task(void *param)
{
    power_state_t state = PWR_OFF;
    bool ir_alarm = false;

    /* 上电即全灭，等待按键开机 */
    ws2812_clear();
    ESP_LOGI(TAG, "task started, state=OFF");

    while (1)
    {
#if IR_ALARM_ENABLE
        /* ===== 红外安全：任何状态下立即停止所有运动 ===== */
        if (ir_safety_is_obstacle())
        {
            if (!ir_alarm)
            {
                ir_alarm = true;

                /* 必须先停 test_ab：它的任务内部会持续下发 PWM，
                 * 只停 motor 会在下一个周期被重新驱动 */
                test_ab_stop();
                motion_mode_stop();
                motor_boost_stop();

                if (state == PWR_ON)
                {
                    ws2812_set_all(C_RED_R, C_RED_G, C_RED_B);
                    ws2812_refresh();
                    beep_on(1000);
                }
                ESP_LOGW(TAG, "IR alarm ON, motion stopped");
            }
        }
        else if (ir_alarm)
        {
            ir_alarm = false;
            beep_off();
            if (state == PWR_ON)
            {
                led_show_on();
            }
            ESP_LOGI(TAG, "IR alarm cleared");
        }
#endif

        switch (state)
        {
        case PWR_OFF:
            if (key_power_level() == 0 && key_hold(LONG_PRESS_MS))
            {
                key_wait_release();
                ESP_LOGI(TAG, "long press -> BOOTING");
                state = PWR_BOOTING;
            }
            break;

        case PWR_BOOTING:
            motor_power_enable(true);                   /* 使能电机供电 */
            ws2812_set_all(C_SKY_R, C_SKY_G, C_SKY_B); /* 6 灯天蓝 */
            ws2812_refresh();
            beep_play_boot();                           /* 嘀嘀嘀嘀嘀嘀 */
            vTaskDelay(pdMS_TO_TICKS(BOOT_HOLD_MS - 6 * 240));
            led_show_on();                              /* 3 灯青绿 */
            ESP_LOGI(TAG, "boot done -> ON");
            state = PWR_ON;
            break;

        case PWR_ON:
            /* 长按 2S 关机 */
            if (key_power_level() == 0 && key_hold(LONG_PRESS_MS))
            {
                key_wait_release();
                ESP_LOGI(TAG, "long press -> SHUTDOWN");
                state = PWR_SHUTDOWN;
            }
            break;

        case PWR_SHUTDOWN:
            beep_off();

            /* 断电前先停所有运动，避免带载断电 */
            test_ab_stop();
            motion_mode_stop();
            motor_boost_stop();

            ws2812_set_all(C_RED_R, C_RED_G, C_RED_B); /* 6 灯红 */
            ws2812_refresh();
            vTaskDelay(pdMS_TO_TICKS(SHUTDOWN_MS));
            ws2812_clear();                            /* 全灭 */
            motor_power_enable(false);                 /* 断开电机供电 = 下电成功 */
            ir_alarm = false;
            ESP_LOGI(TAG, "shutdown done -> OFF, motor power off");
            state = PWR_OFF;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
