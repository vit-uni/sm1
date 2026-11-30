#ifndef SERVICE_MOTOR_CTRL_H
#define SERVICE_MOTOR_CTRL_H

#include <stdint.h>

typedef enum {
    MOTOR_DIR_FORWARD = 0,
    MOTOR_DIR_REVERSE = 1
} motor_dir_t;

/*
 * 电机业务服务：速度斜坡、按摩模式、保护限速。
 * 只调用 device/motor_pwm，不直接访问 HAL；低电事件由 battery_service 发布。
 */
void motor_ctrl_init(void);
void motor_ctrl_set_speed(uint8_t percent, motor_dir_t dir);
void motor_ctrl_stop(void);
void motor_ctrl_on_battery_low(void);

#endif
