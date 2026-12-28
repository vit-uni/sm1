#include "app_init.h"
#include "app_tasks.h"
#include "bsp_init.h"
#include "middleware_init.h"
#include "service_init.h"
#include "axis_ef.h"

#undef TAG
#define TAG "APP_INIT"

void app_init(void)
{
    /* HAL 由 device_init() 内部先初始化（04_bsp → 05_hal），入口层不再直连 05_hal */
    device_init();

    service_init();
    middleware_init();

    /* E/F 点位 + 记忆区间都存 NVS：必须在 middleware_init()（内部 nvs_flash_init）之后 */
    axis_ef_init();

    app_tasks_create();
}
