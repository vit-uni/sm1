#include "service_motor_boost.h"
#include "bsp_motor.h"
#include "bsp_sensor.h"
#include "common.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include <math.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "bsp_bat_adc.h"

#undef TAG
#define TAG "BOOST"

/*==============================================================================
 * 内部常量
 *============================================================================*/
#define PID_TASK_PERIOD_MS 50
#define STALL_TASK_PERIOD_MS 50
#define STALL_DEFAULT_CURRENT 1.5f
#define STALL_DEFAULT_RPM 30.0f
#define STALL_DEFAULT_CONFIRM 5

/* 堵转保护总开关：
 *   1 = 开启（必须有霍尔脉冲，否则 RPM 恒为 0，会一直误判堵转）
 *   0 = 关闭（当前霍尔没装磁铁，RPM 恒 0，必须先关掉才能测试正反转）
 * 装好磁铁、霍尔能正常计数后再改回 1。 */
#define STALL_PROTECT_ENABLE 0

/*==============================================================================
 * 内部状态
 *============================================================================*/
static pid_ctrl_t s_speed_pid;

static volatile bool s_pid_enabled = false;
static volatile float s_target_rpm = 0.0f;
static volatile uint16_t s_target_pwm = 0;
static volatile bool s_dir_forward = true;
static volatile bool s_running = false;

static stall_config_t s_stall_cfg = {
    .current_threshold_a = STALL_DEFAULT_CURRENT,
    .rpm_threshold = STALL_DEFAULT_RPM,
    .confirm_count = STALL_DEFAULT_CONFIRM,
};
static volatile bool s_is_stalled = false;
static volatile uint8_t s_stall_counter = 0;
static stall_callback_t s_stall_cb = NULL;
static void *s_stall_cb_arg = NULL;

static load_adapt_config_t s_load_cfg = {
    .mode = LOAD_ADAPT_OFF,
    .load_high_a = 1.2f,
    .load_low_a = 0.4f,
    .derate_ratio = 0.7f,
    .feedforward_k = 50.0f,
};

/*==============================================================================
 * PID 实现
 *============================================================================*/

void pid_init(pid_ctrl_t *pid, float kp, float ki, float kd,
              float out_min, float out_max)
{
    if (!pid)
        return;
    memset(pid, 0, sizeof(*pid));
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->output_min = out_min;
    pid->output_max = out_max;
    pid->integral_limit = (out_max - out_min) * 0.5f;
}

float pid_compute(pid_ctrl_t *pid, float target, float actual, float dt)
{
    if (!pid || dt <= 0.0f)
        return 0.0f;

    float error = target - actual;

    pid->integral += error * dt;
    if (pid->integral > pid->integral_limit)
        pid->integral = pid->integral_limit;
    if (pid->integral < -pid->integral_limit)
        pid->integral = -pid->integral_limit;

    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;

    float out = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;

    if (out > pid->output_max)
        out = pid->output_max;
    if (out < pid->output_min)
        out = pid->output_min;

    return out;
}

void pid_reset(pid_ctrl_t *pid)
{
    if (!pid)
        return;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
}

/*==============================================================================
 * PID 任务
 *============================================================================*/

static void pid_task(void *arg)
{
    esp_task_wdt_add(NULL);
    const float dt = PID_TASK_PERIOD_MS / 1000.0f;

    while (1)
    {
        esp_task_wdt_reset();

        if (s_pid_enabled && s_running)
        {
            float actual_rpm = sensor_get_rpm();
            float out = pid_compute(&s_speed_pid, s_target_rpm, actual_rpm, dt);

            if (s_load_cfg.mode == LOAD_ADAPT_FEEDFORWARD)
            {
                float current = bat_adc_get_current_a();
                out += current * s_load_cfg.feedforward_k;
                if (out > s_speed_pid.output_max)
                    out = s_speed_pid.output_max;
                if (out < s_speed_pid.output_min)
                    out = s_speed_pid.output_min;
            }

            motor_set_speed((int)out);
        }
        else
        {
            pid_reset(&s_speed_pid);
        }

        vTaskDelay(pdMS_TO_TICKS(PID_TASK_PERIOD_MS));
    }
}

/*==============================================================================
 * 堵转检测任务
 *============================================================================*/

static void stall_task(void *arg)
{
    esp_task_wdt_add(NULL);

    while (1)
    {
        esp_task_wdt_reset();

#if STALL_PROTECT_ENABLE
        if (s_running)
        {
            float current = bat_adc_get_current_a();
            float rpm = sensor_get_rpm();

            if (current > s_stall_cfg.current_threshold_a &&
                rpm < s_stall_cfg.rpm_threshold)
            {

                if (s_stall_counter < 255)
                    s_stall_counter++;

                if (s_stall_counter >= s_stall_cfg.confirm_count)
                {
                    if (!s_is_stalled)
                    {
                        s_is_stalled = true;
                        ESP_LOGE(TAG, "STALL! I=%.2fA, RPM=%.1f", current, rpm);
                        /* 走 motor_boost_stop 而不是 motor_stop：
                         * 必须把 s_running 清掉，否则堵转任务会一直判定并反复停机 */
                        motor_boost_stop();
                        if (s_stall_cb)
                            s_stall_cb(s_stall_cb_arg);
                    }
                }
            }
            else
            {
                s_stall_counter = 0;
                s_is_stalled = false;
            }
        }
        else
        {
            s_stall_counter = 0;
            s_is_stalled = false;
        }
#endif /* STALL_PROTECT_ENABLE */

        vTaskDelay(pdMS_TO_TICKS(STALL_TASK_PERIOD_MS));
    }
}

/*==============================================================================
 * 初始化
 *============================================================================*/

bool motor_boost_init(void)
{
    ESP_LOGI(TAG, "Init motor_boost...");

    pid_init(&s_speed_pid, 1.5f, 0.3f, 0.05f, 0.0f, 1023.0f);

    BaseType_t rc = xTaskCreate(pid_task, "boost_pid", 4096, NULL, 5, NULL);
    if (rc != pdPASS)
    {
        ESP_LOGE(TAG, "pid_task create failed");
        return false;
    }

    rc = xTaskCreate(stall_task, "boost_stall", 4096, NULL, 4, NULL);
    if (rc != pdPASS)
    {
        ESP_LOGE(TAG, "stall_task create failed");
        return false;
    }

    ESP_LOGI(TAG, "motor_boost ready");
    return true;
}

/*==============================================================================
 * 控制接口
 *============================================================================*/

void motor_boost_set_target_rpm(float rpm)
{
    s_target_rpm = rpm;
    s_pid_enabled = true;
    ESP_LOGI(TAG, "target RPM = %.1f", rpm);
}

void motor_boost_set_target_pwm(uint16_t pwm)
{
    if (pwm > 1023)
        pwm = 1023;
    s_target_pwm = pwm;
    s_pid_enabled = false;
    motor_set_speed((int)pwm);
    ESP_LOGI(TAG, "target PWM = %u (open loop)", pwm);
}

void motor_boost_set_direction(bool forward)
{
    s_dir_forward = forward;
    motor_set_dir(forward ? MOTOR_FORWARD : MOTOR_BACKWARD);
}

void motor_boost_start(void)
{
    s_running = true;
    s_is_stalled = false;
    s_stall_counter = 0;

    motor_set_dir(s_dir_forward ? MOTOR_FORWARD : MOTOR_BACKWARD);

    if (s_pid_enabled)
    {
        pid_reset(&s_speed_pid);
    }
    else
    {
        motor_set_speed((int)s_target_pwm);
    }

    ESP_LOGI(TAG, "start, pid=%d, target_rpm=%.1f, target_pwm=%u",
             s_pid_enabled, s_target_rpm, s_target_pwm);
}

void motor_boost_stop(void)
{
    s_running = false;
    motor_stop();
    ESP_LOGI(TAG, "stop");
}

/*==============================================================================
 * S 曲线加减速
 *============================================================================*/

void motor_boost_ramp_s_curve(uint16_t from_pwm, uint16_t to_pwm,
                              uint32_t duration_ms)
{
    ESP_LOGI(TAG, "S-curve: %u -> %u, %lu ms", from_pwm, to_pwm, duration_ms);
    const uint32_t step_ms = 10;
    uint32_t steps = duration_ms / step_ms;
    if (steps == 0)
        steps = 1;

    for (uint32_t i = 0; i <= steps; i++)
    {
        if (motor_abort_ramp)
        {
            ESP_LOGW(TAG, "S-curve aborted");
            return;
        }
        float t = (float)i / (float)steps;
        float s = 0.5f * (1.0f - cosf((float)M_PI * t));
        uint16_t pwm = (uint16_t)(from_pwm + (to_pwm - from_pwm) * s);
        motor_set_speed((int)pwm);
        vTaskDelay(pdMS_TO_TICKS(step_ms));
    }
}

/*==============================================================================
 * 梯形加减速
 *============================================================================*/

void motor_boost_ramp_trapezoid(uint16_t from_pwm, uint16_t to_pwm,
                                uint32_t accel_ms,
                                uint32_t hold_ms,
                                uint32_t decel_ms)
{
    const uint32_t step_ms = 10;

    uint32_t steps = accel_ms / step_ms;
    if (steps > 0)
    {
        for (uint32_t i = 0; i <= steps; i++)
        {
            if (motor_abort_ramp)
                return;
            uint16_t pwm = from_pwm + (to_pwm - from_pwm) * i / steps;
            motor_set_speed((int)pwm);
            vTaskDelay(pdMS_TO_TICKS(step_ms));
        }
    }

    uint32_t hold_steps = hold_ms / step_ms;
    for (uint32_t i = 0; i < hold_steps; i++)
    {
        if (motor_abort_ramp)
            return;
        motor_set_speed((int)to_pwm);
        vTaskDelay(pdMS_TO_TICKS(step_ms));
    }

    steps = decel_ms / step_ms;
    if (steps > 0)
    {
        for (uint32_t i = 0; i <= steps; i++)
        {
            if (motor_abort_ramp)
                return;
            uint16_t pwm = to_pwm - (to_pwm - from_pwm) * i / steps;
            motor_set_speed((int)pwm);
            vTaskDelay(pdMS_TO_TICKS(step_ms));
        }
    }
}

/*==============================================================================
 * 平滑换向
 *============================================================================*/

bool motor_boost_smooth_switch(bool target_forward, float target_rpm,
                               uint32_t duration_ms)
{
    ESP_LOGI(TAG, "smooth switch: fwd=%d, rpm=%.1f", target_forward, target_rpm);

    motor_abort_ramp = false;

    motor_boost_ramp_s_curve((uint16_t)motor_current_speed, 0, duration_ms / 2);

    if (motor_abort_ramp)
    {
        motor_stop();
        return false;
    }

    s_dir_forward = target_forward;
    motor_set_dir(target_forward ? MOTOR_FORWARD : MOTOR_BACKWARD);
    vTaskDelay(pdMS_TO_TICKS(200));

    if (target_rpm > 0.0f)
    {
        s_target_rpm = target_rpm;
        s_pid_enabled = true;
        s_running = true;
        pid_reset(&s_speed_pid);
        motor_set_speed(100);
    }
    else
    {
        s_pid_enabled = false;
        s_target_pwm = 0;
        motor_set_speed(0);
    }

    ESP_LOGI(TAG, "smooth switch done");
    return true;
}

/*==============================================================================
 * 堵转配置
 *============================================================================*/

void motor_boost_set_stall_config(const stall_config_t *cfg)
{
    if (!cfg)
        return;
    s_stall_cfg = *cfg;
    ESP_LOGI(TAG, "stall cfg: I=%.2fA, RPM=%.1f, cnt=%d",
             cfg->current_threshold_a, cfg->rpm_threshold, cfg->confirm_count);
}

const stall_config_t *motor_boost_get_stall_config(void)
{
    return &s_stall_cfg;
}

bool motor_boost_is_stalled(void)
{
    return s_is_stalled;
}

void motor_boost_register_stall_callback(stall_callback_t cb, void *arg)
{
    s_stall_cb = cb;
    s_stall_cb_arg = arg;
}

/*==============================================================================
 * 负载自适应配置
 *============================================================================*/

void motor_boost_set_load_adapt(const load_adapt_config_t *cfg)
{
    if (!cfg)
        return;
    s_load_cfg = *cfg;
    ESP_LOGI(TAG, "load adapt mode=%d", cfg->mode);
}

const load_adapt_config_t *motor_boost_get_load_adapt(void)
{
    return &s_load_cfg;
}

/*==============================================================================
 * 状态查询
 *============================================================================*/

void motor_boost_get_status(motor_boost_status_t *status)
{
    if (!status)
        return;
    status->target_rpm = s_target_rpm;
    status->actual_rpm = sensor_get_rpm();
    status->current_pwm = (uint16_t)motor_current_speed;
    status->direction_forward = s_dir_forward;
    status->pid_enabled = s_pid_enabled;
    status->is_running = s_running;
    status->is_stalled = s_is_stalled;
    status->current_a = bat_adc_get_current_a();
}