/**
 * @file motor.h
 * @brief 电机控制头文件
 */

#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>
#include "common.h"      // motor_direction_t 在这里定义
#include "motion_mode.h" // motion_config_t 在这里定义

#ifdef __cplusplus
extern "C"
{
#endif

/*==============================================================================
 * 宏定义
 *============================================================================*/
#define MOTOR_SPEED_MIN 0
#define MOTOR_SPEED_MAX 1023

    /*==============================================================================
     * 全局变量声明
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
    void motor_emergency_stop(void);
    void motor_get_status(motor_direction_t *dir, uint16_t *speed);
    bool motor_is_running(void);
    void motor_smooth_switch(motor_direction_t target_dir, uint16_t target_speed, uint32_t step_ms);
    void motor_set_speed(int speed);
    void motor_set_dir(motor_direction_t dir);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_H */