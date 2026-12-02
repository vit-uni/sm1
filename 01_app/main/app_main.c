#include "app_init.h"
#include "common.h"
#include "bsp_sensor.h"

#undef TAG
#define TAG "APP_MAIN"

void app_main(void)
{
    app_init();

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "系统已启动，蓝牙已开启");
    ESP_LOGI(TAG, "========================================");

    while (1)
    {
        ESP_LOGI(TAG, "main alive"); // 心跳：确认主循环是否活着
        sensor_print_hall_level();   // ⭐ 加这一行，打印 HA/HB/HC + count + rpm

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
