#include "bsp_init.h"

#include "hal_init.h"
#include "bsp_beep.h"
#include "bsp_key.h"
#include "bsp_motor.h"
#include "bsp_ws2812.h"
#include "bsp_bat_adc.h"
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
    ir_safety_init();
    sensor_init();

    /* 电机转速脉冲输入：GPIO43（原 UART0 TX）重配为普通输入，放最后避免影响前面日志 */
    motor_speed_sensor_init();
}
