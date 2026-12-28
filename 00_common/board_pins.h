/**
 * @file board_pins.h
 * @brief 全板 IO 引脚统一定义（唯一来源）
 *
 * 所有 GPIO 编号只允许在本文件定义，其他文件一律引用 BOARD_* 宏。
 * 改板时只需修改本文件，避免多个文件各写一份导致引脚不一致。
 */

#pragma once

#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ===== 按键 ===== */
#define BOARD_KEY_POWER_GPIO        GPIO_NUM_36   /* 电源按键，按下为低电平 */

/* ===== 电机驱动板（JYQD_V6.3E1） ===== */
#define BOARD_MOTOR_DIR_GPIO        GPIO_NUM_37   /* DIR 方向控制：1=前进 0=后退 */
#define BOARD_MOTOR_PWM_GPIO        GPIO_NUM_38   /* PWM 调速输入（20kHz / 10bit） */
#define BOARD_MOTOR_PWR_EN_GPIO     GPIO_NUM_18   /* 驱动板供电高边开关使能，高有效 */
#define BOARD_MOTOR_SPEED_GPIO      GPIO_NUM_43   /* 驱动板 Signal 转速脉冲输入（FG） */

/* ===== 霍尔传感器（A/B/C 三相） ===== */
#define BOARD_HALL_A_GPIO           GPIO_NUM_42
#define BOARD_HALL_B_GPIO           GPIO_NUM_41
#define BOARD_HALL_C_GPIO           GPIO_NUM_40

/* ===== 红外避障 ===== */
#define BOARD_IR_SAFETY_GPIO        GPIO_NUM_34   /* 高电平=检测到障碍物 */

/* ===== WS2812 灯带 ===== */
#define BOARD_WS2812_GPIO           GPIO_NUM_39

/* ===== 蜂鸣器 ===== */
#define BOARD_BEEP_GPIO             GPIO_NUM_9

/* ===== I2C（IP2366 电量计） ===== */
#define BOARD_I2C_SCL_GPIO          GPIO_NUM_5
#define BOARD_I2C_SDA_GPIO          GPIO_NUM_6

/* ===== 电池电压 / 电机电流 / 风扇 NTC（ADC） ===== */
#define BOARD_BAT_VOLT_GPIO         GPIO_NUM_14   /* 电池电压分压 → ADC2_CH3 */
#define BOARD_BAT_CUR_GPIO          GPIO_NUM_17   /* 电机支路电流 INA199 → ADC2_CH6（旧板 GPIO1/ADC1_CH0） */
#define BOARD_FAN_NTC_GPIO          GPIO_NUM_8    /* 风扇 NTC 分压 → ADC1_CH7 */

/* ===== IP2366 控制脚 ===== */
#define BOARD_IP2366_INT_GPIO       GPIO_NUM_33   /* INT 唤醒/状态输出，高有效 */
#define BOARD_IP2366_EN_GPIO        GPIO_NUM_21   /* EN(IP_KEY) 唤醒脉冲输出 */

#ifdef __cplusplus
}
#endif
