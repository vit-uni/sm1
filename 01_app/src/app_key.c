#include "app_key.h"
#include "common.h"
#include "bsp_key.h"
#include "bsp_beep.h"
#include "bsp_ws2812.h"
#include "bsp_ir_safety.h"
#include "bsp_motor.h"
#include "service_motor_boost.h"
#include "service_motion_mode.h"
#include "axis_ef.h"
#include "test_ab.h"
#include "jog.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"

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

#define C_BLUE_R 0     /* 蓝（上电初/待机指示） */
#define C_BLUE_G 0
#define C_BLUE_B 255

/* ===== 时长 ===== */
#define LONG_PRESS_MS 2000   /* 长按 2S */
#define BOOT_HOLD_MS  2000   /* 开机：6 灯全亮保持 2S，之后前 3 灯常亮 */
#define SHUTDOWN_MS   2000   /* 关机：6 灯红保持 2S，之后驱动板下电 */

/* 红外报警开关（IR_ALARM_ENABLE / IR_TEST_MODE）统一定义在 bsp_ir_safety.h，
 * 避免两个文件各写一份导致"只打印"却仍被停机。 */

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
#if IR_ALARM_ENABLE || !IR_TEST_MODE
    bool ir_alarm = false;
#endif

    /* 上电成功指示：第一颗灯亮蓝色，等待按键开机 */
    ws2812_set_all(0, 0, 0);
    ws2812_set_pixel(0, C_BLUE_R, C_BLUE_G, C_BLUE_B);
    ws2812_refresh();
    ESP_LOGI(TAG, "task started, state=OFF (LED1 blue = power on)");

    while (1)
    {
        /* 按键按下/松开边沿打印 */
        static int s_last_key_level = 1;
        int key_level = key_power_level();
        if (s_last_key_level == 1 && key_level == 0)
        {
            ESP_LOGI(TAG, "KEY pressed (GPIO%d)", (int)KEY_POWER_GPIO);
        }
        else if (s_last_key_level == 0 && key_level == 1)
        {
            ESP_LOGI(TAG, "KEY released (GPIO%d)", (int)KEY_POWER_GPIO);
        }
        s_last_key_level = key_level;

#if IR_ALARM_ENABLE || !IR_TEST_MODE
        /* ===== 红外触发处理 =====
         * 当前策略：只亮红灯提示，不停电机、不蜂鸣 */
        if (ir_safety_is_obstacle())
        {
            if (!ir_alarm)
            {
                ir_alarm = true;

                /* 红外只报警，不停电机：触发后仅 WS2812 亮红灯 */
#if IR_ALARM_ENABLE
                if (state == PWR_ON)
                {
                    ws2812_set_all(C_RED_R, C_RED_G, C_RED_B);
                    ws2812_refresh();
                }
#endif

                ESP_LOGW(TAG, "IR alarm ON, LED red (motor keeps running)");
            }
        }
        else if (ir_alarm)
        {
            ir_alarm = false;
#if IR_ALARM_ENABLE
            if (state == PWR_ON)
            {
                led_show_on();
            }
#endif
            ESP_LOGI(TAG, "IR alarm cleared");
        }
#endif

        switch (state)
        {
        case PWR_OFF:
        {
            /* 待机/上电初指示：第一颗灯常亮蓝色（广播是否启动都保持蓝色） */
            static int8_t s_last_adv = -1;
            int8_t adv = (ble_hs_synced() && ble_gap_adv_active()) ? 1 : 0;

            if (adv != s_last_adv)
            {
                s_last_adv = adv;
                ws2812_set_all(0, 0, 0);
                ws2812_set_pixel(0, C_BLUE_R, C_BLUE_G, C_BLUE_B);
                ws2812_refresh();
                ESP_LOGI(TAG, "DIAG adv_active=%d (LED1 blue)", adv);
            }

            if (key_power_level() == 0 && key_hold(LONG_PRESS_MS))
            {
                key_wait_release();
                ESP_LOGI(TAG, "long press -> BOOTING");
                state = PWR_BOOTING;
            }
            break;
        }

        case PWR_BOOTING:
        {
            uint32_t t0 = now_ms();

            motor_power_enable(true);                   /* 使能电机供电 */
            ws2812_set_all(C_SKY_R, C_SKY_G, C_SKY_B); /* 6 灯全亮（天蓝） */
            ws2812_refresh();
            beep_play_boot();                           /* 嘀嘀嘀嘀嘀嘀 */

            /* 6 灯全亮保持 2S（以实际耗时为准，蜂鸣器静音也不影响时序） */
            while (now_ms() - t0 < BOOT_HOLD_MS)
            {
                vTaskDelay(pdMS_TO_TICKS(10));
            }

            led_show_on();                              /* 保持前 3 灯常亮（青绿） */
            ESP_LOGI(TAG, "boot done -> ON");
            state = PWR_ON;
            break;
        }

        case PWR_ON:
        {
            /* 长按 2S 关机；短按统计双击，双击 = 前进/后退各 10cm 往返点动
             * 注：记忆区间功能由 BLE 指令（0x0512~0x0519）控制，与本地按键无关 */
            static uint32_t s_last_click_ms = 0;
            static uint8_t s_click_cnt = 0;

            if (key_power_level() == 0)
            {
                if (key_hold(LONG_PRESS_MS))
                {
                    key_wait_release();
                    ESP_LOGI(TAG, "long press -> SHUTDOWN");
                    state = PWR_SHUTDOWN;
                    break;
                }

                /* key_hold 返回 false = 未按满 2s，即一次短按 */

                /* 点动进行中：按一下立即停止，不再累计双击 */
                if (jog_is_active())
                {
                    jog_stop();
                    s_click_cnt = 0;
                    ESP_LOGI(TAG, "jog stopped by key");
                    break;
                }

                uint32_t t = now_ms();
                if (s_click_cnt > 0 && (t - s_last_click_ms) <= 500)
                    s_click_cnt++;
                else
                    s_click_cnt = 1;
                s_last_click_ms = t;

                ESP_LOGI(TAG, "short press, click=%u", s_click_cnt);

                if (s_click_cnt >= 2)
                {
                    s_click_cnt = 0;
                    ESP_LOGI(TAG, "double click -> jog 10cm round trip (loop)");

                    /* 先停掉所有会抢 PWM 的模块 */
                    test_ab_stop();
                    test_hall_travel_stop();
                    test_hall_cycle_stop();
                    motion_mode_stop();
                    axis_ef_stop();
                    axis_ef_zone_stop();
                    motor_boost_stop();

                    jog_round_trip(jog_get_default_dist()); /* 上电默认 10cm，可被指令改 */
                }
            }
            break;
        }

        case PWR_SHUTDOWN:
            beep_off();

            /* 断电前先停所有运动，避免带载断电 */
            jog_stop();
            test_ab_stop();
            test_hall_travel_stop();
            test_hall_cycle_stop();
            motion_mode_stop();
            axis_ef_stop();
            axis_ef_zone_stop();
            motor_boost_stop();

            ws2812_set_all(C_RED_R, C_RED_G, C_RED_B); /* 6 灯红 */
            ws2812_refresh();
            vTaskDelay(pdMS_TO_TICKS(SHUTDOWN_MS));
            motor_power_enable(false);                 /* 断开电机供电 = 下电成功 */

            /* 回到上电初状态：第一颗灯亮蓝色（其余熄灭） */
            ws2812_set_all(0, 0, 0);
            ws2812_set_pixel(0, C_BLUE_R, C_BLUE_G, C_BLUE_B);
            ws2812_refresh();
#if IR_ALARM_ENABLE || !IR_TEST_MODE
            ir_alarm = false;
#endif
            ESP_LOGI(TAG, "shutdown done -> OFF, motor power off");
            state = PWR_OFF;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
