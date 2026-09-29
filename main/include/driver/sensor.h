#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ===== 霍尔 GPIO 定义 ===== */
#define HALL_A_GPIO GPIO_NUM_10
#define HALL_B_GPIO GPIO_NUM_11
#define HALL_C_GPIO GPIO_NUM_12

/* ===== 电机极对数，根据铭牌改 ===== */
#define MOTOR_POLE_PAIRS  7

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
void hall_cal_print_current(void);

#ifdef __cplusplus
}
#endif