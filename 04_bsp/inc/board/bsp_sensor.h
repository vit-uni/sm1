#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ===== 霍尔 GPIO 定义 ===== */
// 新
#define HALL_A_GPIO GPIO_NUM_42
#define HALL_B_GPIO GPIO_NUM_41
#define HALL_C_GPIO GPIO_NUM_40

// 旧
// #define HALL_A_GPIO GPIO_NUM_10
// #define HALL_B_GPIO GPIO_NUM_11
// #define HALL_C_GPIO GPIO_NUM_12


/* ===== 磁环 / 轮系标定参数（测距用） =====
 * 圆板装在轮轴上，轮径 44mm，圆板一圈 6 个状态跳变
 * 加磁铁（多极对）后只需改 HALL_PULSES_PER_REV，其余自动换算
 */
#define HALL_PULSES_PER_REV    6        /* 圆板转一圈的状态跳变数 */
#define WHEEL_CIRC_CM          13.82f   /* 轮周长 = π × 44mm */
#define PULSES_PER_CM          ((float)HALL_PULSES_PER_REV / WHEEL_CIRC_CM)
#define CM2PULSES(cm)          ((uint32_t)((cm) * PULSES_PER_CM + 0.5f))

/* ===== 方向枚举 ===== */
typedef enum {
    HALL_DIR_UNKNOWN = 0,
    HALL_DIR_FORWARD,
    HALL_DIR_REVERSE
} hall_direction_t;

/* ===== 核心函数 ===== */
void sensor_init(void);
uint8_t sensor_get_hall_state(void);
int32_t sensor_get_count(void);
void sensor_clear_count(void);
hall_direction_t sensor_get_direction(void);

/* ===== 圈数计数 ===== */
int32_t sensor_get_forward_cycles(void);
int32_t sensor_get_reverse_cycles(void);
int32_t sensor_get_net_cycles(void);
void sensor_clear_all(void);

/* ===== 转速 ===== */
float sensor_get_rpm(void);
void sensor_start_rpm_timer(void);

/* ===== 调试 ===== */
void sensor_print_hall_level(void);

/* ===== 标定测试 ===== */
void hall_cal_start(void);
void hall_cal_stop(void);
void hall_cal_dump(void);   /* 任务上下文调用：输出 ISR 缓存的标定序列 */

#ifdef __cplusplus
}
#endif