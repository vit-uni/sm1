#include "device_init.h"
#include "beep.h"
#include "relay.h"
#include "key.h"
#include "motor.h"
#include "ws2812.h"
#include "driver/bat_adc.h"
#include "ir_safety.h"
#include "sensor.h"

void device_init(void)
{
    /* 初始化顺序与 sm0 app_init_all() 保持一致 */
    beep_init();
    relay_init();
    key_init();
    motor_init();
    ws2812_init();
    bat_adc_init();
    ir_safety_init();
    sensor_init();
}
