#include "service_init.h"
#include "service_motor_boost.h"
#include "service_motion_mode.h"
#include "bsp_ir_safety.h"
#include "fan_ntc.h"
#include "hall_report.h"

void service_init(void)
{
    motor_boost_init();
    fan_ntc_init();
    hall_report_init();

    /* 红外只报警（红灯），不停电机：不注册停机回调。
     * 若将来要恢复联锁，改为 ir_safety_register_stop_cb(motion_mode_stop); */
}
