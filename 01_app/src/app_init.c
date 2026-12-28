#include "app_init.h"
#include "app_tasks.h"
#include "bsp_init.h"
#include "middleware_init.h"
#include "service_init.h"
#include "bsp_sensor.h"
#include "axis_ef.h"

#undef TAG
#define TAG "APP_INIT"

/* 调试开关：1 = 上电即进入霍尔标定模式，每秒 dump 状态跳变序列
 * 用于确认磁环真实的每圈跳变数与方向序列，测完改回 0 */
#define HALL_CAL_ON_BOOT 0

void app_init(void)
{
    /* HAL 由 device_init() 内部先初始化（04_bsp → 05_hal），入口层不再直连 05_hal */
    device_init();

#if HALL_CAL_ON_BOOT
    hall_cal_start();
#endif

    service_init();
    middleware_init();

    /* E/F 点位 + 记忆区间都存 NVS：必须在 middleware_init()（内部 nvs_flash_init）之后 */
    axis_ef_init();

    app_tasks_create();
}
 