/**
 * @file ir_safety.h
 * @brief 红外安全检测模块 - 头文件
 */

#ifndef IR_SAFETY_H
#define IR_SAFETY_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"

#ifdef __cplusplus 
extern "C" {
#endif

/* ===== 红外传感器 GPIO 定义 ===== */
#define IR_SAFETY_GPIO GPIO_NUM_3

/* ===== 红外策略（当前需求） =====
 * 红外触发只做提示，不干预电机：
 *   - 电机继续按原指令运行，不因障碍物停机
 *   - 开机状态下触发时 WS2812 6 灯变红，障碍物移开后恢复青绿
 *   - 不蜂鸣
 *
 * IR_TEST_MODE：1 = 绝不停机（保留宏仅为兼容历史代码）
 * IR_ALARM_ENABLE：1 = 触发时亮红灯
 */
#define IR_TEST_MODE 1
#define IR_ALARM_ENABLE 1

/* ===== 公共函数 ===== */
void ir_safety_init(void);
void ir_safety_start_task(void); 
bool ir_safety_is_obstacle(void);
int ir_safety_get_level(void);
void ir_safety_task(void *param);
#ifdef __cplusplus
}
#endif

#endif /* IR_SAFETY_H */