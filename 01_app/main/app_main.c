#include "app_init.h"
#include "common.h"
#include "esp_system.h"

#undef TAG
#define TAG "APP_MAIN"

void app_main(void)
{
    /* 诊断：电池供电搜不到蓝牙时，看这里是 5(BROWNOUT) 还是正常 3(SW) */
    ESP_LOGW(TAG, "reset reason=%d (3=SW复位 4=PANIC 5=掉压 6=TASK_WDT 7=WDT)",
             (int)esp_reset_reason());

    app_init();

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "系统已启动，蓝牙已开启");
    ESP_LOGI(TAG, "========================================");

    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
