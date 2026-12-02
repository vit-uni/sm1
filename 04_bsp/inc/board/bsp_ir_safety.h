/**
 * @file bsp_ir_safety.h
 * @brief 红外安全检测模块 - 头文件
 */

#ifndef BSP_IR_SAFETY_H
#define BSP_IR_SAFETY_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"

#ifdef __cplusplus 
extern "C" {
#endif

/* ===== 红外传感器 GPIO 定义 ===== */
#define IR_SAFETY_GPIO GPIO_NUM_3

/* ===== 公共函数 ===== */
void ir_safety_init(void);
void ir_safety_start_task(void); 
bool ir_safety_is_obstacle(void);
int ir_safety_get_level(void);
void ir_safety_task(void *param);
#ifdef __cplusplus
}
#endif

#endif /* BSP_IR_SAFETY_H */