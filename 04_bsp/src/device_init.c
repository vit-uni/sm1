#include "device_init.h"

#include "beep.h"
#include "key.h"
#include "motor.h"
#include "ws2812.h"
#include "bat_adc.h"
#include "fuel_gauge.h"
#include "ir_safety.h"
#include "sensor.h"
#include "esp_log.h"

#undef TAG
#define TAG "DEVICE_INIT"

void device_init(void)
{
    /* 初始化顺序与 sm0 app_init_all() 保持一致 */
    /* 蜂鸣器静音由 beep.c 的 BEEP_ENABLE 统一控制（当前 =0，不碰 LEDC） */
    beep_init();
    key_init();
    motor_init();
    ws2812_init();
    bat_adc_init();

    /*
     * 电池管理芯片（当前为 IP2366）走 fuel_gauge 抽象。
     * 芯片不在线时不阻塞启动，电池服务可退回 ADC 电压趋势判断。
     */
    esp_err_t ret = fuel_gauge_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "fuel gauge init failed: %s", esp_err_to_name(ret));
    }

    ir_safety_init();
    sensor_init();
}
