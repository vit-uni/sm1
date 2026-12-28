#include "app_tasks.h"
#include "common.h"
#include "middleware_ble_stack.h"
#include "app_key.h"
#include "bsp_ir_safety.h"
#include "service_bat_mgr.h"

#undef TAG
#define TAG "APP_TASKS"

void app_tasks_create(void)
{
    BaseType_t rc;

    rc = xTaskCreate(nimble_host_task, "NimBLE Host", 4 * 1024, NULL, 5, NULL);
    if (rc != pdPASS)
    {
        ESP_LOGE(TAG, "nimble_host_task failed");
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
        ESP_LOGE(TAG, "ir_safety_task failed");
        return;
    }

    /* 电池管理：1s 周期采样 + SOC 积分 + 状态机。
     * 优先级 3 低于按键（4），避免 I2C/ADC 采样抢占按键响应。 */
    rc = xTaskCreate(bat_mgr_task, "BAT_MGR", 4 * 1024, NULL, 3, NULL);
    if (rc != pdPASS)
    {
        ESP_LOGE(TAG, "bat_mgr_task failed");
        return;
    }
}
