#ifndef MIDDLEWARE_BLE_STACK_H
#define MIDDLEWARE_BLE_STACK_H

int ble_stack_init(void);

/* NimBLE 主机任务入口（原 sm0 app_init.c 内 nimble_host_task），由 01_app 创建任务时使用。 */
void nimble_host_task(void *param);

#endif
