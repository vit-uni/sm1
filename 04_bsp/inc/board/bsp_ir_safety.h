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

/* ===== 安全联锁回调 =====
 * 检测到障碍物后要执行的动作由上层注册（当前由 02_service 注册 motion_mode_stop），
 * 这样 04_bsp 不必直接 include 并调用 service 层函数，避免反向依赖。
 * 未注册时只报警不停机（原 IR_TEST_MODE 语义保留）。 */
typedef void (*ir_safety_stop_cb_t)(void);
void ir_safety_register_stop_cb(ir_safety_stop_cb_t cb);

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