#ifndef DEVICE_MOTOR_PWM_H
#define DEVICE_MOTOR_PWM_H

#include <stdint.h>

typedef enum {
    MOTOR_PWM_DIR_FORWARD = 0,
    MOTOR_PWM_DIR_REVERSE = 1
} motor_pwm_dir_t;

/*
 * 电机功率输出设备：ESP32 只负责 PWM 占空比和方向 GPIO。
 * FOC 由外部驱动完成，本层不实现按摩模式等业务。
 */
int motor_pwm_init(void);
int motor_pwm_set(uint8_t duty_percent, motor_pwm_dir_t dir);
int motor_pwm_brake(void);

#endif
