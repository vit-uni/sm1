/**
 * @file service_motor_boost.c
 * @brief 电机控制服务实现（PWM 开环调速 + 方向 + 启停状态）
 */

#include "service_motor_boost.h"
#include "bsp_motor.h"
#include "bsp_bat_adc.h"
#include "common.h"
#include "esp_log.h"

#undef TAG
#define TAG "BOOST"

#define MOTOR_BOOST_PWM_MAX 1023

/*==============================================================================
 * 内部状态
 *============================================================================*/
static volatile uint16_t s_target_pwm = 0;
static volatile bool s_dir_forward = true;
static volatile bool s_running = false;

bool motor_boost_init(void)
{
    ESP_LOGI(TAG, "Init motor_boost...");
    s_target_pwm = 0;
    s_dir_forward = true;
    s_running = false;
    return true;
}

void motor_boost_set_target_pwm(uint16_t pwm)
{
    if (pwm > MOTOR_BOOST_PWM_MAX)
        pwm = MOTOR_BOOST_PWM_MAX;
    s_target_pwm = pwm;
    motor_set_speed((int)pwm);
    ESP_LOGI(TAG, "target PWM = %u", pwm);
}

void motor_boost_set_direction(bool forward)
{
    s_dir_forward = forward;
    motor_set_dir(forward ? MOTOR_FORWARD : MOTOR_BACKWARD);
}

void motor_boost_start(void)
{
    s_running = true;
    motor_set_dir(s_dir_forward ? MOTOR_FORWARD : MOTOR_BACKWARD);
    motor_set_speed((int)s_target_pwm);
    ESP_LOGI(TAG, "start, target_pwm=%u", s_target_pwm);
}

void motor_boost_stop(void)
{
    s_running = false;
    motor_stop();
    ESP_LOGI(TAG, "stop");
}

void motor_boost_get_status(motor_boost_status_t *status)
{
    if (!status)
        return;
    status->current_pwm = (uint16_t)motor_current_speed;
    status->direction_forward = s_dir_forward;
    status->is_running = s_running;
    status->current_a = bat_adc_get_current_a();
}
