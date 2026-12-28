/**
 * @file service_motor_boost.h
 * @brief 电机控制服务（PWM 开环调速 + 方向 + 启停状态）
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool motor_boost_init(void);

void motor_boost_set_target_pwm(uint16_t pwm);
void motor_boost_set_direction(bool forward);
void motor_boost_start(void);
void motor_boost_stop(void);

typedef struct {
    uint16_t current_pwm;
    bool     direction_forward;
    bool     is_running;
    float    current_a;
} motor_boost_status_t;

void motor_boost_get_status(motor_boost_status_t *status);

#ifdef __cplusplus
}
#endif
