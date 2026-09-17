/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

/* Includes */
#include "common.h"
#include "gap.h"
#include "gatt_svc.h"
#include "led.h"
#include "beep.h"
#include "key.h"
#include "relay.h"
#include "ws2812.h"
#include "sensor.h"
#include "motor.h"

#include <inttypes.h> /* PRId32 格式化宏 */

/* Library function declarations */
void ble_store_config_init(void);

/* Private function declarations */
static void on_stack_reset(int reason);
static void on_stack_sync(void);
static void nimble_host_config_init(void);
static void nimble_host_task(void *param);
static void ws2812_blink_task(void *param);

/* Private functions */

/*
 *  Stack event callback functions
 *      - on_stack_reset is called when host resets BLE stack due to errors
 *      - on_stack_sync is called when host has synced with controller
 */
static void on_stack_reset(int reason)
{
    ESP_LOGI(TAG, "nimble stack reset, reset reason: %d", reason);
}

static void on_stack_sync(void)
{
    /* On stack sync, do advertising initialization */
    adv_init();
}

static void nimble_host_config_init(void)
{
    /* Set host callbacks */
    ble_hs_cfg.reset_cb = on_stack_reset;
    ble_hs_cfg.sync_cb = on_stack_sync;
    ble_hs_cfg.gatts_register_cb = gatt_svr_register_cb;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    /* Store host configuration */
    ble_store_config_init();
}

static void nimble_host_task(void *param)
{
    ESP_LOGI(TAG, "nimble host task has been started!");

    /* This function won't return until nimble_port_stop() is executed */
    nimble_port_run();

    /* Clean up at exit */
    vTaskDelete(NULL);
}

/* ========== WS2812 状态与闪烁任务 ========== */
static ws2812_state_t g_ws_state = WS2812_STATE_NORMAL;
static uint8_t g_ws_level = 3; /* 普通状态下的电量等级 1~6 */

static void ws2812_blink_task(void *param)
{
    bool on = false;

    while (1)
    {
        if (g_ws_state == WS2812_STATE_CHARGING)
        {
            on = !on;
            if (on)
            {
                ws2812_show_charging();
            }
            else
            {
                ws2812_clear();
            }
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        else
        {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

/* ========== 主入口 ========== */
void app_main(void)
{
    BaseType_t rc = 0;
    esp_err_t ret;

    /* 主循环状态变量 */
    static bool relay_state = false;    /* 继电器总开关状态 */
    static bool led_state = false;      /* LED 分开关状态 */
    static int32_t last_hall_count = 0; /* 上次霍尔脉冲数 */

    /* ========== 外设初始化（硬件层，最早执行）========== */
    led_init();    /* 板载 LED — PWM 调光 */
    beep_init();   /* 无源蜂鸣器 — GPIO39 */
    relay_init();  /* 继电器 — GPIO40，高电平吸合 */
    key_init();    /* KEY_POWER(GPIO0) + KEY_LED(GPIO45) + KEY_RGB(GPIO48) */
    sensor_init(); /* 三路霍尔传感器 */
    hall_cal_start();
    // TEST_LOCK: motor_init() 会产生 PWM 信号，可能干扰霍尔测试，暂时注释
    //  motor_init();
    ws2812_init();

    last_hall_count = sensor_get_count();
    // TEST_LOCK: ws2812_show_state() 会占用 CPU，暂时注释
    //  ws2812_show_state(g_ws_state, g_ws_level);

    /* ========== BLE / NVS 初始化 ========== */
    // TEST_LOCK: BLE 初始化会占用大量 CPU 和内存，可能影响霍尔测试，暂时注释
    //  ret = nvs_flash_init();
    //  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
    //      ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    //  {
    //      ESP_ERROR_CHECK(nvs_flash_erase());
    //      ret = nvs_flash_init();
    //  }
    //  if (ret != ESP_OK)
    //  {
    //      ESP_LOGE(TAG, "failed to initialize nvs flash, error code: %d", ret);
    //      return;
    //  }

    // ret = nimble_port_init();
    // if (ret != ESP_OK)
    // {
    //     ESP_LOGE(TAG, "failed to initialize nimble stack, error code: %d", ret);
    //     return;
    // }

    // #if CONFIG_BT_NIMBLE_GAP_SERVICE
    // rc = gap_init();
    // if (rc != 0)
    // {
    //     ESP_LOGE(TAG, "failed to initialize GAP service, error code: %d", rc);
    //     return;
    // }
    // #endif

    // rc = gatt_svc_init();
    // if (rc != 0)
    // {
    //     ESP_LOGE(TAG, "failed to initialize GATT server, error code: %d", rc);
    //     return;
    // }

    // nimble_host_config_init();

    // rc = xTaskCreate(nimble_host_task, "NimBLE Host", 4 * 1024, NULL, 5, NULL);
    // if (rc != pdPASS)
    // {
    //     ESP_LOGE(TAG, "failed to create NimBLE host task");
    //     return;
    // }

    // TEST_LOCK: ws2812_blink_task 会不断刷新灯，干扰霍尔测试，暂时注释
    //  rc = xTaskCreate(ws2812_blink_task, "WS2812 Blink", 3 * 1024, NULL, 4, NULL);
    //  if (rc != pdPASS)
    //  {
    //      ESP_LOGE(TAG, "failed to create WS2812 blink task");
    //      return;
    //  }

    /* ========== 主循环：霍尔测试模式 ========== */
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "🔧 霍尔传感器测试模式");
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "请用磁铁绕三个霍尔传感器转一圈");
    ESP_LOGI(TAG, "========================================");

    while (1)
    {
        // TEST_LOCK: 霍尔测试期间，按键和继电器逻辑暂时注释
        //  /* ---------- KEY_POWER：继电器总开关 ---------- */
        //  if (key_power_pressed())
        //  {
        //      relay_state = !relay_state;

        //     if (relay_state)
        //     {
        //         relay_on();
        //         beep_play_twinkle();
        //         if (led_state)
        //         {
        //             led_on();
        //         }
        //         ESP_LOGI(TAG, "KEY_POWER: relay ON");
        //     }
        //     else
        //     {
        //         relay_off();
        //         led_state = false;
        //         led_off();
        //         beep_play_poweroff();
        //         ESP_LOGI(TAG, "KEY_POWER: relay OFF (LED disabled)");
        //     }
        // }

        // /* ---------- KEY_LED：LED 亮度切换 ---------- */
        // if (key_led_pressed())
        // {
        //     if (relay_state)
        //     {
        //         led_next_brightness();
        //         led_state = led_is_on();
        //         ESP_LOGI(TAG, "KEY_LED: brightness changed");
        //     }
        //     else
        //     {
        //         ESP_LOGI(TAG, "KEY_LED: relay is OFF, LED disabled");
        //     }
        // }

        // /* ---------- KEY_RGB：WS2812 状态切换 ---------- */
        // if (key_rgb_pressed())
        // {
        //     switch (g_ws_state)
        //     {
        //     case WS2812_STATE_NORMAL:
        //         g_ws_state = WS2812_STATE_CHARGING;
        //         break;
        //     case WS2812_STATE_CHARGING:
        //         g_ws_state = WS2812_STATE_FULL;
        //         break;
        //     case WS2812_STATE_FULL:
        //         g_ws_state = WS2812_STATE_ERROR;
        //         break;
        //     case WS2812_STATE_ERROR:
        //     default:
        //         g_ws_state = WS2812_STATE_NORMAL;
        //         break;
        //     }

        //     ws2812_show_state(g_ws_state, g_ws_level);
        //     ESP_LOGI(TAG, "WS2812 state -> %d", (int)g_ws_state);
        // }

        /* ---------- 霍尔传感器：读取脉冲/圈数 ---------- */
        int32_t now_count = sensor_get_count();
        int32_t now_net = sensor_get_net_cycles();

        if (now_count != last_hall_count)
        {
            ESP_LOGI(TAG, "Hall count=%" PRId32 ", net_cycles=%" PRId32 ", dir=%d",
                     now_count, now_net, (int)sensor_get_direction());
            last_hall_count = now_count;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}