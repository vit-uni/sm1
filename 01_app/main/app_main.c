#include "app_init.h"
#include "common.h"
#include "bsp_sensor.h"
#include "esp_system.h"
#include "driver/gpio.h"

#undef TAG
#define TAG "APP_MAIN"

/* 诊断心跳脚：程序正常运行时每秒翻转一次，
 * 万用表量到约 1.6V 抖动 = 程序在跑；恒定 0V/3.3V = 程序没跑
 * （复位循环 / 停在下载模式 / 供电不足）。确认板上 GPIO5 未被占用。 */
#define DIAG_HB_GPIO GPIO_NUM_5

void app_main(void)
{
    gpio_config_t hb = {
        .pin_bit_mask = 1ULL << DIAG_HB_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&hb);
    gpio_set_level(DIAG_HB_GPIO, 1);

    /* 诊断：电池供电搜不到蓝牙时，看这里是 5(BROWNOUT) 还是正常 3(SW) */
    ESP_LOGW(TAG, "reset reason=%d (3=SW复位 4=PANIC 5=掉压 6=TASK_WDT 7=WDT)",
             (int)esp_reset_reason());

    app_init();

    /* 走到这里说明初始化没卡死 */
    gpio_set_level(DIAG_HB_GPIO, 0);

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "系统已启动，蓝牙已开启");
    ESP_LOGI(TAG, "========================================");

    while (1)
    {
        /* 诊断心跳：每秒翻转一次 */
        vTaskDelay(pdMS_TO_TICKS(1000));

    }
}
