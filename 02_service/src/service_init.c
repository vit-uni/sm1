#include "service_init.h"
#include "service_motor_boost.h"
#include "service_motion_mode.h"
#include "bsp_ir_safety.h"

void service_init(void)
{
    motor_boost_init();

    /* 红外安全联锁：04_bsp 只负责检测并回调，具体动作由 service 层注入，
     * 避免 bsp 反向 include / 调用 service 层（消除 04→02 的反向依赖）。 */
    ir_safety_register_stop_cb(motion_mode_stop);
}
