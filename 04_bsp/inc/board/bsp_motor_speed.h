/**
 * @file bsp_motor_speed.h
 * @brief 电机转速脉冲采集（驱动板 Signal 脚 -> BOARD_MOTOR_SPEED_GPIO）
 *
 * 【计数方式】
 *   GPIO 上升沿中断累加脉冲总数（单调递增，任务侧用差值算每秒脉冲数，无清零竞争）。
 *   转速：RPM = 每秒脉冲数 × 60 / MOTOR_SPEED_PULSES_PER_REV
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C"
{
#endif

/* ===== 标定参数 ===== */
/* 每转脉冲数：按 JYQD Signal 实际输出标定，取 10 脉冲/转 */
#define MOTOR_SPEED_PULSES_PER_REV  10
/* 有效边沿：GPIO_INTR_POSEDGE / GPIO_INTR_NEGEDGE / GPIO_INTR_ANYEDGE */
#define MOTOR_SPEED_INTR_TYPE       GPIO_INTR_POSEDGE

/* ===== 连接测试开关 =====
 * 1 = 引脚配成输出，每 5s 翻转一次电平，用于量线确认连接；此时不做脉冲采集
 * 0 = 正常模式：输入 + 中断脉冲计数
 */
#define MOTOR_SPEED_GPIO_TEST        0
#define MOTOR_SPEED_TEST_PERIOD_MS   5000

/**
 * @brief 初始化转速引脚为输入 + 上升沿中断计数
 * @note 必须在启动后（UART 日志输出完成后）调用；会解除 UART0 TX 引脚复用
 */
void motor_speed_sensor_init(void);

/** @brief 获取累计脉冲数（单调递增，32 位回绕安全） */
uint32_t motor_speed_get_total_pulses(void);

/**
 * @brief 由窗口内脉冲数与耗时换算转速
 * @param pulses     窗口内脉冲数
 * @param elapsed_ms 窗口时长（毫秒，不能为 0）
 * @return 转速 RPM（按 MOTOR_SPEED_PULSES_PER_REV 换算）
 */
float motor_speed_pulses_to_rpm(uint32_t pulses, uint32_t elapsed_ms);

/** @brief 由窗口内脉冲数与耗时换算每秒脉冲数（PPS） */
uint32_t motor_speed_pulses_to_pps(uint32_t pulses, uint32_t elapsed_ms);

#ifdef __cplusplus
}
#endif
