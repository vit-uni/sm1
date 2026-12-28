/**
 * @file bsp_ir_safety.h
 * @brief 红外避障检测接口
 */

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 1 = 触发时 WS2812 亮红灯；0 = 不改变灯效 */
#define IR_ALARM_ENABLE 1

/** @brief 初始化红外检测 GPIO */
void ir_safety_init(void);

/** @brief 红外检测任务（50ms 轮询） */
void ir_safety_task(void *param);

/** @brief 当前是否检测到障碍物 */
bool ir_safety_is_obstacle(void);

#ifdef __cplusplus
}
#endif
