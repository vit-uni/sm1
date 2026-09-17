/**
 * @file motor.c
 * @brief 电机控制实现
 */

#include "motor.h"
#include "sensor.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include "esp_task_wdt.h"

// ===== 覆盖 common.h 中的 TAG =====
#undef TAG
#define TAG "MOTOR"

/*==============================================================================
 * 引脚定义
 *============================================================================*/
#define MOTOR_DIR_PIN GPIO_NUM_7
#define MOTOR_SPEED_PIN GPIO_NUM_9

/*==============================================================================
 * PWM配置
 *============================================================================*/
#define PWM_FREQ_HZ 20000
#define PWM_RESOLUTION LEDC_TIMER_10_BIT
#define PWM_TIMER LEDC_TIMER_0
#define PWM_CHANNEL LEDC_CHANNEL_0
#define PWM_SPEED_MODE LEDC_LOW_SPEED_MODE

/*==============================================================================
 * 全局变量
 *============================================================================*/
volatile bool motor_abort_ramp = false;
QueueHandle_t motor_queue = NULL;
int motor_current_speed = 0;
int motor_current_dir = MOTOR_FORWARD;

/*==============================================================================
 * 静态变量
 *============================================================================*/
static motor_direction_t current_dir = MOTOR_FORWARD;
static uint16_t current_speed = 0;

/*==============================================================================
 * 私有函数声明
 *============================================================================*/
static void motor_set_pwm_duty(uint16_t duty);
static void motor_set_direction(motor_direction_t dir);

/*==============================================================================
 * 私有函数实现
 *============================================================================*/

static void motor_set_pwm_duty(uint16_t duty)
{
    if (duty > 1023)
        duty = 1023;
    ledc_set_duty(PWM_SPEED_MODE, PWM_CHANNEL, duty);
    ledc_update_duty(PWM_SPEED_MODE, PWM_CHANNEL);
}

static void motor_set_direction(motor_direction_t dir)
{
    if (dir == MOTOR_FORWARD)
    {
        gpio_set_level(MOTOR_DIR_PIN, 1);
        ESP_LOGD(TAG, "Direction: FORWARD");
    }
    else
    {
        gpio_set_level(MOTOR_DIR_PIN, 0);
        ESP_LOGD(TAG, "Direction: BACKWARD");
    }
    vTaskDelay(pdMS_TO_TICKS(50));
}

/*==============================================================================
 * 公共函数实现
 *============================================================================*/

void motor_init(void)
{
    ESP_LOGI(TAG, "Initializing motor...");

    gpio_reset_pin(MOTOR_DIR_PIN);
    gpio_set_direction(MOTOR_DIR_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(MOTOR_DIR_PIN, 0);

    ledc_timer_config_t timer_conf = {
        .speed_mode = PWM_SPEED_MODE,
        .timer_num = PWM_TIMER,
        .duty_resolution = PWM_RESOLUTION,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK};
    ledc_timer_config(&timer_conf);

    ledc_channel_config_t channel_conf = {
        .speed_mode = PWM_SPEED_MODE,
        .channel = PWM_CHANNEL,
        .timer_sel = PWM_TIMER,
        .gpio_num = MOTOR_SPEED_PIN,
        .duty = 0,
        .hpoint = 0};
    ledc_channel_config(&channel_conf);

    motor_control(MOTOR_FORWARD, 0);
    ESP_LOGI(TAG, "Motor initialized");
}

void motor_control(motor_direction_t dir, uint16_t speed)
{
    ESP_LOGD(TAG, "control: dir=%d, speed=%d", dir, speed);

    if (speed == 0)
    {
        motor_set_pwm_duty(0);
        current_speed = 0;
        motor_current_speed = 0;
        current_dir = dir;
        ESP_LOGD(TAG, "Motor stopped");
        return;
    }

    if (dir != current_dir)
    {
        motor_set_direction(dir);
        current_dir = dir;
    }

    motor_set_pwm_duty(speed);
    current_speed = speed;
    motor_current_speed = speed;
    motor_current_dir = dir;

    ESP_LOGD(TAG, "Motor: %s, speed=%d",
             (dir == MOTOR_FORWARD) ? "FWD" : "REV", speed);
}

void motor_stop(void)
{
    ESP_LOGI(TAG, "Motor stop");
    motor_control(current_dir, 0);
    motor_abort_ramp = false;

    if (motor_queue != NULL)
    {
        xQueueReset(motor_queue);
    }
}

void motor_emergency_stop(void)
{
    ESP_LOGW(TAG, "EMERGENCY STOP!");
    motor_set_pwm_duty(0);
    gpio_set_level(MOTOR_DIR_PIN, 0);
    current_dir = MOTOR_FORWARD;
    current_speed = 0;
    motor_current_speed = 0;
    motor_abort_ramp = false;
}

void motor_get_status(motor_direction_t *dir, uint16_t *speed)
{
    if (dir)
        *dir = current_dir;
    if (speed)
        *speed = current_speed;
}

bool motor_is_running(void)
{
    return current_speed > 0;
}

void motor_smooth_switch(motor_direction_t target_dir, uint16_t target_speed, uint32_t step_ms)
{
    ESP_LOGI(TAG, "Smooth switch: dir=%d, speed=%d", target_dir, target_speed);

    motor_abort_ramp = false;

    int cur_speed = motor_current_speed;
    int cur_dir = motor_current_dir;

    if (cur_speed == 0)
    {
        ESP_LOGI(TAG, "First start with acceleration");

        motor_set_direction(target_dir);

        for (int s = 30; s < 100 && !motor_abort_ramp; s += 5)
        {
            motor_set_speed(s);
            vTaskDelay(pdMS_TO_TICKS(30));
        }

        for (int s = 100; s < target_speed && !motor_abort_ramp; s += 10)
        {
            motor_set_speed(s);
            vTaskDelay(pdMS_TO_TICKS(20));
        }

        if (!motor_abort_ramp)
        {
            motor_set_speed(target_speed);
            motor_current_speed = target_speed;
            motor_current_dir = target_dir;
        }
        return;
    }

    if (cur_dir != target_dir)
    {
        while (cur_speed > 0 && !motor_abort_ramp)
        {
            cur_speed -= 5;
            if (cur_speed < 0)
                cur_speed = 0;
            motor_set_speed(cur_speed);
            vTaskDelay(pdMS_TO_TICKS(20));
        }

        if (motor_abort_ramp)
        {
            motor_set_speed(0);
            return;
        }

        vTaskDelay(pdMS_TO_TICKS(100));
        motor_set_direction(target_dir);
        vTaskDelay(pdMS_TO_TICKS(50));
        cur_speed = 0;
    }

    while (cur_speed < target_speed && !motor_abort_ramp)
    {
        cur_speed += 5;
        if (cur_speed > target_speed)
            cur_speed = target_speed;
        motor_set_speed(cur_speed);
        vTaskDelay(pdMS_TO_TICKS(step_ms));
    }

    if (!motor_abort_ramp)
    {
        motor_current_speed = target_speed;
        motor_current_dir = target_dir;
    }

    ESP_LOGI(TAG, "Smooth switch complete, speed=%d", motor_current_speed);
}

void motor_set_speed(int speed)
{
    if (speed < 0)
        speed = 0;
    if (speed > 1023)
        speed = 1023;

    motor_set_pwm_duty((uint16_t)speed);
    motor_current_speed = speed;

    if (speed == 0)
    {
        current_speed = 0;
    }

    ESP_LOGD(TAG, "Speed set to: %d", speed);
}

void motor_set_dir(motor_direction_t dir)
{
    motor_set_direction(dir);
    current_dir = dir;
    motor_current_dir = dir;
    ESP_LOGD(TAG, "Direction set to: %s",
             (dir == MOTOR_FORWARD) ? "FWD" : "REV");
}