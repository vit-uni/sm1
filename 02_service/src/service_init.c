#include "service_init.h"
#include "service_motor_boost.h"
#include "service_motion_mode.h"
#include "service_bat_mgr.h"
#include "bsp_ir_safety.h"
#include "fan_ntc.h"
#include "hall_report.h"
#include "speed_report.h"

void service_init(void)
{
    motor_boost_init();
    fan_ntc_init();
    hall_report_init();
    speed_report_init();

    /* 红外只报警（红灯），不停电机：不注册停机回调。
     * 若将来要恢复联锁，改为 ir_safety_register_stop_cb(motion_mode_stop); */

    /*
     * 电池服务：初始化放在这里而不是 device_init()，因为零点标定需要
     * 先确认 IP2366 的 Vbus/充电状态（见 bat_mgr_init 的实现说明）。
     * 任务本身由 app_tasks_create() 创建。
     */
    bat_mgr_init();
}
