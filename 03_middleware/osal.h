#ifndef MIDDLEWARE_OSAL_H
#define MIDDLEWARE_OSAL_H

#include <stdint.h>

/*
 * FreeRTOS 抽象层：上层只依赖 task/queue/event/timer 抽象，
 * 不直接散落 xTaskCreate 调用。
 */
typedef void (*osal_task_fn_t)(void *arg);

int osal_task_create(osal_task_fn_t fn, void *arg, const char *name, uint32_t stack_bytes);

#endif
