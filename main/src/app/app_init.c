#include "app_init.h"
#include "common.h"
#include "middleware_gap.h"
#include "middleware_gatt_svc.h"
#include "bsp_beep.h"
#include "bsp_key.h"
#include "bsp_relay.h"
#include "bsp_ws2812.h"
#include "bsp_sensor.h"
#include "bsp_motor.h"
#include "service_motor_boost.h"
#include "bsp_bat_adc.h"
#include "app_key.h"
#include "app_ws2812.h"
#include "bsp_ir_safety.h"

#undef TAG
#define TAG "APP_INIT"

/* 调试开关：1 = 上电即进入霍尔标定模式，每秒 dump 状态跳变序列
 * 用于确认磁环真实的每圈跳变数与方向序列，测完改回 0 */
#define HALL_CAL_ON_BOOT 0

void ble_store_config_init(void);

static void on_stack_reset(int reason)
{
    ESP_LOGI(TAG, "nimble stack reset, reset reason: %d", reason);
}

static void on_stack_sync(void)
{
    adv_init();
}

static void nimble_host_config_init(void)
{
    ble_hs_cfg.reset_cb = on_stack_reset;
    ble_hs_cfg.sync_cb = on_stack_sync;
    ble_hs_cfg.gatts_register_cb = gatt_svr_register_cb;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    ble_store_config_init();
}

static void nimble_host_task(void *param)
{
    ESP_LOGI(TAG, "nimble host task has been started!");
    nimble_port_run();
    vTaskDelete(NULL);
}

void app_init_all(void)
{
    beep_init();
    relay_init();
    key_init();
    motor_init();
    ws2812_init();
    bat_adc_init();
    motor_boost_init();
    ir_safety_init(); // ⭐ 加上这行
    sensor_init();

#if HALL_CAL_ON_BOOT
    hall_cal_start();
#endif

    app_ws2812_show_default();

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs init failed: %d", ret);
        return;
    }

    ret = nimble_port_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "nimble init failed: %d", ret);
        return;
    }

#if CONFIG_BT_NIMBLE_GAP_SERVICE
    if (gap_init() != 0)
    {
        ESP_LOGE(TAG, "gap_init failed");
        return;
    }
#endif

    if (gatt_svc_init() != 0)
    {
        ESP_LOGE(TAG, "gatt_svc_init failed");
        return;
    }

    nimble_host_config_init();

    ESP_LOGI(TAG, "All init done");
}

void app_start_tasks(void)
{
    BaseType_t rc;
    rc = xTaskCreate(nimble_host_task, "NimBLE Host", 4 * 1024, NULL, 5, NULL);
    if (rc != pdPASS)
    {
        ESP_LOGE(TAG, "nimble_host_task failed");
        return;
    }

    rc = xTaskCreate(app_ws2812_blink_task, "WS2812 Blink", 3 * 1024, NULL, 4, NULL);
    if (rc != pdPASS)
    {
        ESP_LOGE(TAG, "ws2812_blink_task failed");
        return;
    }

    rc = xTaskCreate(app_key_task, "APP_KEY", 3 * 1024, NULL, 4, NULL);
    if (rc != pdPASS)
    {
        ESP_LOGE(TAG, "app_key_task failed");
        return;
    }

    rc = xTaskCreate(ir_safety_task, "APP_IR_SAFETY", 3 * 1024, NULL, 4, NULL);
    if (rc != pdPASS)
    {
        ESP_LOGE(TAG, "ir_safety_start_task failed");
        return;
    }
} 