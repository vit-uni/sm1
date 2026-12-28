/**
 * @file bsp_motor.h
 * @brief 电机控制接口（JYQD 驱动板：PWM 调速 + DIR 方向）
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*==============================================================================
 * 电机方向定义
 *============================================================================*/
typedef enum
{
    MOTOR_FORWARD = 0,
    MOTOR_BACKWARD = 1,
} motor_direction_t;

/*==============================================================================
 * 全局状态（供运动控制模块读取/打断）
 *============================================================================*/
extern volatile bool motor_abort_ramp;
extern int motor_current_speed;
extern int motor_current_dir;

/*==============================================================================
 * 电机控制接口
 *============================================================================*/
void motor_init(void);
void motor_control(motor_direction_t dir, uint16_t speed);
void motor_stop(void);
void motor_set_speed(int speed);
void motor_set_dir(motor_direction_t dir);
void motor_set_speed_direct(uint16_t speed);

/**
 * @brief 电机电源使能（B_EN 高边开关，高电平使能）
 * @param en true=给电机驱动板供电，false=断电
 * @note 关断前应先 motor_stop()，避免带电状态下突然断电
 */
void motor_power_enable(bool en);

#ifdef __cplusplus
}
#endif
