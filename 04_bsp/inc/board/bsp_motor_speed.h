/**
 * @file bsp_motor_speed.h
 * @brief 电机转速脉冲采集（JYQD_V6.3E1 的 Signal 脚 -> GPIO43）
 *
 * 【硬件连接】
 *   JYQD_V6.3E1 "Signal"（电机转速脉冲输出）→ 电平转换/分压到 3.3V → ESP32-S3 GPIO43。
 *   注意：ESP32-S3 IO 不耐 5V/12V/24V，Signal 若是高压脉冲必须先分压/电平转换。
 *   注意：GPIO43 默认是 UART0 TX（日志控制台），本模块初始化时会把它重配为普通输入，
 *        之后 UART0 不再输出日志（USB Serial/JTAG 副控制台仍可看日志）。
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

/* ===== 引脚 / 标定参数 ===== */
#define MOTOR_SPEED_GPIO            GPIO_NUM_43
/* 每转脉冲数：按 JYQD Signal 实际输出标定
 * 实测三点标定（上升沿计数）：
 *   低速 2378 RPM / 396 PPS、中速 3300 RPM / 550 PPS、高速 4186 RPM / 697 PPS
 *   PPR = 60 × PPS / RPM ≈ 9.99 / 10.0 / 9.99 → 取 10 脉冲/转 */
#define MOTOR_SPEED_PULSES_PER_REV  10
/* 有效边沿：GPIO_INTR_POSEDGE / GPIO_INTR_NEGEDGE / GPIO_INTR_ANYEDGE */
#define MOTOR_SPEED_INTR_TYPE       GPIO_INTR_POSEDGE

/* ===== 连接测试开关 =====
 * 1 = GPIO43 配成输出，每 5s 翻转一次电平（高 5s / 低 5s），用于量线确认连接；
 *     此时不做脉冲采集、不上报转速。测试时注意：若 Signal 是驱动板主动输出，
 *     请先断开驱动板端或确认不会对顶，避免两个输出短路。
 * 0 = 正常模式：GPIO43 为输入 + 中断脉冲计数
 */
#define MOTOR_SPEED_GPIO_TEST        0
#define MOTOR_SPEED_TEST_PERIOD_MS   5000

/**
 * @brief 初始化 GPIO43 为普通输入 + 上升沿中断计数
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
