/**
 * @file middleware_ble_stack.c
 * @brief NimBLE 协议栈初始化与主机任务
 *
 * 函数体移植自 sm0 main/src/app/app_init.c（nimble 相关部分），未改动逻辑。
 */

#include "middleware_ble_stack.h"
#include "common.h"
#include "middleware_gap.h"
#include "middleware_gatt_svc.h"

#undef TAG
#define TAG "BLE_STACK"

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

void nimble_host_task(void *param)
{
    ESP_LOGI(TAG, "nimble host task has been started!");
    nimble_port_run();
    vTaskDelete(NULL);
}

int ble_stack_init(void)
{
    /* NimBLE 的 INFO 日志（如 notify 收发）太吵：只保留 WARNING 及以上 */
    esp_log_level_set("NimBLE", ESP_LOG_WARN);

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
        return ret;
    }

    ret = nimble_port_init();
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "nimble init failed: %d", ret);
        return ret;
    }

#if CONFIG_BT_NIMBLE_GAP_SERVICE
    if (gap_init() != 0)
    {
        ESP_LOGE(TAG, "gap_init failed");
        return -1;
    } 
#endif

    if (gatt_svc_init() != 0)
    {
        ESP_LOGE(TAG, "gatt_svc_init failed");
        return -1;
    }

    nimble_host_config_init();

    ESP_LOGI(TAG, "All init done");
    return 0;
}
