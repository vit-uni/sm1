#include "bsp_init.h"

#include "hal_init.h"
#include "bsp_beep.h"
#include "bsp_key.h"
#include "bsp_motor.h"
#include "bsp_ws2812.h"
#include "bsp_bat_adc.h"
#include "bsp_fuel_gauge.h"
#include "bsp_ir_safety.h"
#include "bsp_sensor.h"
#include "bsp_motor_speed.h"
#include "esp_log.h"

#undef TAG
#define TAG "DEVICE_INIT"

void device_init(void)
{
    /*
     * HAL 由 BSP 自己初始化（04_bsp → 05_hal）：入口层不再直接调用 hal_init()，
     * 依赖方向保持 01_app → 04_bsp → 05_hal，顺序仍在所有器件初始化之前。
     */
    hal_init();

    /* 初始化顺序与 sm0 app_init_all() 保持一致 */
    /* 蜂鸣器静音由 beep.c 的 BEEP_ENABLE 统一控制（当前 =0，不碰 LEDC） */
    beep_init();
    key_init();
    motor_init();
    ws2812_init();

    /* 上电成功指示：第一颗灯亮蓝色（其余熄灭） */
    ws2812_set_all(0, 0, 0);
    ws2812_set_pixel(0, 0, 0, 255);
    ws2812_refresh();
    ESP_LOGI(TAG, "power on LED: WS2812[0] ON (blue)");

    bat_adc_init();

    /*
     * 电池管理芯片（当前为 IP2366）走 fuel_gauge 抽象。
     * 芯片不在线时不阻塞启动，电池服务可退回 ADC 电压趋势判断。
     */
    esp_err_t ret = bsp_fuel_gauge_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "fuel gauge init failed: %s", esp_err_to_name(ret));
    }

    ir_safety_init();
    sensor_init();

    /* 电机转速脉冲输入：GPIO43（原 UART0 TX）重配为普通输入，放最后避免影响前面日志 */
    motor_speed_sensor_init();
}
