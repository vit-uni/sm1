/**
 * @file bsp_sensor.h
 * @brief 霍尔传感器接口（三路霍尔脉冲计数 + 方向 + 转速）
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ===== 磁环 / 轮系标定参数（测距用） =====
 * 圆板装在轮轴上，轮径 44mm，圆板一圈 6 个状态跳变
 * 加磁铁（多极对）后只需改 HALL_PULSES_PER_REV，其余自动换算
 */
#define HALL_PULSES_PER_REV    6        /* 圆板转一圈的状态跳变数 */
#define WHEEL_CIRC_CM          13.82f   /* 轮周长 = π × 44mm */
#define PULSES_PER_CM          ((float)HALL_PULSES_PER_REV / WHEEL_CIRC_CM)

/* ===== 方向枚举 ===== */
typedef enum {
    HALL_DIR_UNKNOWN = 0,
    HALL_DIR_FORWARD,
    HALL_DIR_REVERSE
} hall_direction_t;

/* ===== 核心函数 ===== */
void sensor_init(void);
int32_t sensor_get_count(void);
hall_direction_t sensor_get_direction(void);
float sensor_get_rpm(void);

#ifdef __cplusplus
}
#endif
