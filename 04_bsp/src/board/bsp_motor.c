/**
 * @file bsp_motor.c
 * @brief 电机控制实现（JYQD 驱动板：PWM 调速 + DIR 方向）
 */

#include "bsp_motor.h"
#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#undef TAG
#define TAG "MOTOR"

/*==============================================================================
 * 配置参数
 *============================================================================*/
#define MOTOR_PWM_FREQ_HZ      20000
#define MOTOR_PWM_RESOLUTION   LEDC_TIMER_10_BIT
#define MOTOR_PWM_TIMER        LEDC_TIMER_0
#define MOTOR_PWM_CHANNEL      LEDC_CHANNEL_0
#define MOTOR_PWM_SPEED_MODE   LEDC_LOW_SPEED_MODE
#define MOTOR_PWM_DUTY_MAX     1023

/* 驱动板供电常开：1 = 上电即拉高并一直保持，关机流程也不断电；0 = 由按键开关机流程控制 */
#define MOTOR_PWR_ALWAYS_ON    0

/*==============================================================================
 * 全局变量（供运动控制模块读取/打断）
 *============================================================================*/
volatile bool motor_abort_ramp = false;
int motor_current_speed = 0;
int motor_current_dir = MOTOR_FORWARD;

/*==============================================================================
 * 静态变量
 *============================================================================*/
static motor_direction_t s_current_dir = MOTOR_FORWARD;
static uint16_t s_current_speed = 0;

/*==============================================================================
 * 私有函数
 *============================================================================*/
static void motor_set_pwm_duty(uint16_t duty)
{
    if (duty > MOTOR_PWM_DUTY_MAX)
    {
        duty = MOTOR_PWM_DUTY_MAX;
    }
    ledc_set_duty(MOTOR_PWM_SPEED_MODE, MOTOR_PWM_CHANNEL, duty);
    ledc_update_duty(MOTOR_PWM_SPEED_MODE, MOTOR_PWM_CHANNEL);
}

static void motor_set_direction(motor_direction_t dir)
{
    int level = (dir == MOTOR_FORWARD) ? 1 : 0;
    gpio_set_level(BOARD_MOTOR_DIR_GPIO, level);
    ESP_LOGI(TAG, "DIR pin(GPIO%d)=%d -> %s", (int)BOARD_MOTOR_DIR_GPIO, level,
             (dir == MOTOR_FORWARD) ? "FORWARD" : "BACKWARD");
    vTaskDelay(pdMS_TO_TICKS(50));
}

/*==============================================================================
 * 公共函数实现
 *============================================================================*/

void motor_init(void)
{
    ESP_LOGI(TAG, "Initializing motor...");

    /* 电机电源使能脚：高边开关经 NPN 驱动，下拉确保未驱动时截止 */
    gpio_config_t pwr_conf = {
        .pin_bit_mask = 1ULL << BOARD_MOTOR_PWR_EN_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&pwr_conf));

#if MOTOR_PWR_ALWAYS_ON
    gpio_set_level(BOARD_MOTOR_PWR_EN_GPIO, 1);
    ESP_LOGI(TAG, "motor power ALWAYS ON, GPIO%d=%d", (int)BOARD_MOTOR_PWR_EN_GPIO,
             gpio_get_level(BOARD_MOTOR_PWR_EN_GPIO));
#else
    gpio_set_level(BOARD_MOTOR_PWR_EN_GPIO, 0);
#endif

    gpio_reset_pin(BOARD_MOTOR_DIR_GPIO);
    gpio_set_direction(BOARD_MOTOR_DIR_GPIO, GPIO_MODE_OUTPUT);

    /* 方向引脚必须与 s_current_dir 对齐，否则首次 FORWARD 会漏设方向 */
    motor_set_direction(MOTOR_FORWARD);
    s_current_dir = MOTOR_FORWARD;

    ledc_timer_config_t timer_conf = {
        .speed_mode = MOTOR_PWM_SPEED_MODE,
        .timer_num = MOTOR_PWM_TIMER,
        .duty_resolution = MOTOR_PWM_RESOLUTION,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    ledc_channel_config_t channel_conf = {
        .speed_mode = MOTOR_PWM_SPEED_MODE,
        .channel = MOTOR_PWM_CHANNEL,
        .timer_sel = MOTOR_PWM_TIMER,
        .gpio_num = BOARD_MOTOR_PWM_GPIO,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel_conf));

    motor_control(MOTOR_FORWARD, 0);
    ESP_LOGI(TAG, "Motor initialized");
}

void motor_power_enable(bool en)
{
#if MOTOR_PWR_ALWAYS_ON
    if (!en)
    {
        ESP_LOGI(TAG, "Motor power OFF ignored (GPIO%d 常开)", (int)BOARD_MOTOR_PWR_EN_GPIO);
        return;
    }
#endif

    gpio_set_level(BOARD_MOTOR_PWR_EN_GPIO, en ? 1 : 0);
    ESP_LOGI(TAG, "Motor power %s", en ? "ON" : "OFF");
}

void motor_control(motor_direction_t dir, uint16_t speed)
{
    ESP_LOGD(TAG, "control: dir=%d, speed=%d", dir, speed);

    if (speed == 0)
    {
        motor_set_pwm_duty(0);
        s_current_speed = 0;
        motor_current_speed = 0;
        s_current_dir = dir;
        ESP_LOGD(TAG, "Motor stopped");
        return;
    }

    if (dir != s_current_dir)
    {
        motor_set_direction(dir);
        s_current_dir = dir;
    }

    motor_set_pwm_duty(speed);
    s_current_speed = speed;
    motor_current_speed = speed;
    motor_current_dir = dir;

    ESP_LOGD(TAG, "Motor: %s, speed=%d", (dir == MOTOR_FORWARD) ? "FWD" : "REV", speed);
}

void motor_stop(void)
{
    ESP_LOGI(TAG, "Motor stop");
    motor_abort_ramp = true;

    motor_set_pwm_duty(0);
    motor_current_speed = 0;
    s_current_speed = 0;

    vTaskDelay(pdMS_TO_TICKS(100));
    motor_abort_ramp = false;
}

void motor_set_speed(int speed)
{
    if (speed < 0)
    {
        speed = 0;
    }
    if (speed > MOTOR_PWM_DUTY_MAX)
    {
        speed = MOTOR_PWM_DUTY_MAX;
    }

    motor_set_pwm_duty((uint16_t)speed);
    motor_current_speed = speed;
    s_current_speed = (uint16_t)speed;

    ESP_LOGD(TAG, "Speed set to: %d", speed);
}

void motor_set_dir(motor_direction_t dir)
{
    motor_set_direction(dir);
    s_current_dir = dir;
    motor_current_dir = dir;
    ESP_LOGD(TAG, "Direction set to: %s", (dir == MOTOR_FORWARD) ? "FWD" : "REV");
}

void motor_set_speed_direct(uint16_t speed)
{
    if (speed > MOTOR_PWM_DUTY_MAX)
    {
        speed = MOTOR_PWM_DUTY_MAX;
    }

    motor_set_pwm_duty(speed);
    motor_current_speed = speed;
    s_current_speed = speed;

    ESP_LOGD(TAG, "Speed changed directly to %d", speed);
}
