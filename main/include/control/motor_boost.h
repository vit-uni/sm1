#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*==============================================================================
 * PID 控制器
 *============================================================================*/

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float prev_error;
    float integral_limit;
    float output_min;
    float output_max;
} pid_ctrl_t;

void  pid_init(pid_ctrl_t *pid, float kp, float ki, float kd,
               float out_min, float out_max);
float pid_compute(pid_ctrl_t *pid, float target, float actual, float dt);
void  pid_reset(pid_ctrl_t *pid);

/*==============================================================================
 * 电机增强模块
 *============================================================================*/

bool motor_boost_init(void);

void motor_boost_set_target_rpm(float rpm);
void motor_boost_set_target_pwm(uint16_t pwm);
void motor_boost_set_direction(bool forward);
void motor_boost_start(void);
void motor_boost_stop(void);

bool motor_boost_smooth_switch(bool target_forward, float target_rpm,
                               uint32_t duration_ms);

/*==============================================================================
 * 加减速曲线
 *============================================================================*/

void motor_boost_ramp_s_curve(uint16_t from_pwm, uint16_t to_pwm,
                              uint32_t duration_ms);

void motor_boost_ramp_trapezoid(uint16_t from_pwm, uint16_t to_pwm,
                                uint32_t accel_ms,
                                uint32_t hold_ms,
                                uint32_t decel_ms);

/*==============================================================================
 * 堵转检测
 *============================================================================*/

typedef struct {
    float   current_threshold_a;
    float   rpm_threshold;
    uint8_t confirm_count;
} stall_config_t;

void                  motor_boost_set_stall_config(const stall_config_t *cfg);
const stall_config_t *motor_boost_get_stall_config(void);
bool                  motor_boost_is_stalled(void);

typedef void (*stall_callback_t)(void *arg);
void motor_boost_register_stall_callback(stall_callback_t cb, void *arg);

/*==============================================================================
 * 负载自适应
 *============================================================================*/

typedef enum {
    LOAD_ADAPT_OFF = 0,
    LOAD_ADAPT_DERATE,
    LOAD_ADAPT_FEEDFORWARD,
} load_adapt_mode_t;

typedef struct {
    load_adapt_mode_t mode;
    float load_high_a;
    float load_low_a;
    float derate_ratio;
    float feedforward_k;
} load_adapt_config_t;

void                        motor_boost_set_load_adapt(const load_adapt_config_t *cfg);
const load_adapt_config_t  *motor_boost_get_load_adapt(void);

/*==============================================================================
 * 状态查询
 *============================================================================*/

typedef struct {
    float    target_rpm;
    float    actual_rpm;
    uint16_t current_pwm;
    bool     direction_forward;
    bool     pid_enabled;
    bool     is_running;
    bool     is_stalled;
    float    current_a;
} motor_boost_status_t;

void motor_boost_get_status(motor_boost_status_t *status);

#ifdef __cplusplus
}
#endif