#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"

/* ===== 霍尔 GPIO 定义 ===== */
#define HALL_A_GPIO GPIO_NUM_16 // 你实际接的 GPIO
#define HALL_B_GPIO GPIO_NUM_18
#define HALL_C_GPIO GPIO_NUM_19

/* ===== 方向枚举 ===== */
typedef enum
{
    HALL_DIR_UNKNOWN = 0,
    HALL_DIR_FORWARD,
    HALL_DIR_REVERSE,
} hall_direction_t;

/* ===== 公共函数声明 ===== */
void sensor_init(void);
uint8_t sensor_get_hall_state(void);

int32_t sensor_get_count(void);
void sensor_clear_count(void);

hall_direction_t sensor_get_direction(void);

int32_t sensor_get_forward_cycles(void);
int32_t sensor_get_reverse_cycles(void);
int32_t sensor_get_net_cycles(void);
void sensor_clear_all(void);

void sensor_print_hall_level(void);

// TEST
/*==============================================================================
 * 霍尔标定测试函数 (调试用)
 *============================================================================*/

// TEST 启动霍尔标定模式
void hall_cal_start(void);

// TEST 停止霍尔标定模式
void hall_cal_stop(void);

// TEST 打印当前霍尔状态
void hall_cal_print_current(void);