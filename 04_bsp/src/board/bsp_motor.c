/**
 * @file bsp_motor.c
 * @brief 电机控制实现
 */

#include "bsp_motor.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "bsp_ws2812.h"
#include "bsp_sensor.h"
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

// ===== 覆盖 common.h 中的 TAG =====
#undef TAG
#define TAG "MOTOR"

/*==============================================================================
 * 引脚定义
 *============================================================================*/
#define MOTOR_DIR_PIN GPIO_NUM_37  
#define MOTOR_SPEED_PIN GPIO_NUM_38

/* 电机电源使能：B_EN -> R2 -> Q1(NPN) -> Q2(PMOS 高边开关)，高电平使能
 * 注意：GPIO37/38 属于 ESP32-S3 的 SPI0/PSRAM 保留脚组(35~37)，
 *       若模组为 Octal PSRAM 则不可用作 GPIO；本板未启用 PSRAM，故实际可用。 */
// 新 放电
#define MOTOR_PWR_EN_PIN GPIO_NUM_18
// 旧 放电·
//#define MOTOR_PWR_EN_PIN GPIO_NUM_36
/* 驱动板供电常开：1 = GPIO18 上电即拉高并一直保持，
 *                      不按键控制，关机流程也不会断电（插电池就有电）
 *                  0 = 由按键开机/关机流程控制 */
#define MOTOR_PWR_ALWAYS_ON 0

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
        ESP_LOGI(TAG, "DIR pin(GPIO%d)=1 -> FORWARD", MOTOR_DIR_PIN);
    }
    else
    {
        gpio_set_level(MOTOR_DIR_PIN, 0);
        ESP_LOGI(TAG, "DIR pin(GPIO%d)=0 -> BACKWARD", MOTOR_DIR_PIN);
    }
    vTaskDelay(pdMS_TO_TICKS(50));
}

/*==============================================================================
 * 公共函数实现
 *============================================================================*/

void motor_init(void)
{
    ESP_LOGI(TAG, "Initializing motor...");

    /* 电机电源使能脚：常开或按键控制见 MOTOR_PWR_ALWAYS_ON */
    gpio_config_t pwr_conf = {
        .pin_bit_mask = 1ULL << MOTOR_PWR_EN_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE, /* 未驱动时确保 NPN 截止 */
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&pwr_conf));

#if MOTOR_PWR_ALWAYS_ON
    /* 常开：插上电池即给驱动板供电，不等按键 */
    gpio_set_level(MOTOR_PWR_EN_PIN, 1);
    ESP_LOGI(TAG, "motor power ALWAYS ON, GPIO%d=%d", MOTOR_PWR_EN_PIN,
             gpio_get_level(MOTOR_PWR_EN_PIN));
#else
    gpio_set_level(MOTOR_PWR_EN_PIN, 0);
#endif

    gpio_reset_pin(MOTOR_DIR_PIN);
    gpio_set_direction(MOTOR_DIR_PIN, GPIO_MODE_OUTPUT);

    /* 方向引脚必须与 current_dir 对齐：
     * motor_control() 仅在 dir != current_dir 时才设置方向引脚，
     * 若这里保持低电平而 current_dir 初始已是 FORWARD，
     * 首次 FORWARD 会漏设方向（引脚仍为低电平），表现为电机不转或反向顶死。 */
    motor_set_direction(MOTOR_FORWARD);
    current_dir = MOTOR_FORWARD;

    ledc_timer_config_t timer_conf = {.speed_mode = PWM_SPEED_MODE,
                                      .timer_num = PWM_TIMER,
                                      .duty_resolution = PWM_RESOLUTION,
                                      .freq_hz = PWM_FREQ_HZ,
                                      .clk_cfg = LEDC_AUTO_CLK};
    ledc_timer_config(&timer_conf);

    ledc_channel_config_t channel_conf = {.speed_mode = PWM_SPEED_MODE,
                                          .channel = PWM_CHANNEL,
                                          .timer_sel = PWM_TIMER,
                                          .gpio_num = MOTOR_SPEED_PIN,
                                          .duty = 0,
                                          .hpoint = 0};
    ledc_channel_config(&channel_conf);

    motor_control(MOTOR_FORWARD, 0);
    ESP_LOGI(TAG, "Motor initialized");
}

void motor_power_enable(bool en)
{
#if MOTOR_PWR_ALWAYS_ON
    /* 常开：忽略关机流程的断电请求，保证驱动板一直有电 */
    if (!en)
    {
        ESP_LOGI(TAG, "Motor power OFF ignored (GPIO18 常开)");
        return;
    }
#endif

    gpio_set_level(MOTOR_PWR_EN_PIN, en ? 1 : 0);
    ESP_LOGI(TAG, "Motor power %s", en ? "ON" : "OFF");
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

    ESP_LOGD(TAG, "Motor: %s, speed=%d", (dir == MOTOR_FORWARD) ? "FWD" : "REV", speed);
}

void motor_stop(void)
{
    ESP_LOGI(TAG, "Motor stop");
    motor_abort_ramp = true;

    motor_set_pwm_duty(0);
    motor_current_speed = 0;
    current_speed = 0;

    if (motor_queue != NULL)
    {
        xQueueReset(motor_queue);
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    motor_abort_ramp = false;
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

bool motor_is_running(void) { return motor_current_speed > 0; }

void motor_smooth_switch(motor_direction_t target_dir, uint16_t target_speed, uint32_t step_ms)
{
    ESP_LOGI(TAG, "Smooth switch: dir=%d, speed=%d", target_dir, target_speed);

    /* ⭐ 1. 清除中断标志 */
    motor_abort_ramp = false;

    int cur_speed = motor_current_speed;
    int cur_dir = motor_current_dir;

    ESP_LOGI(TAG, "Current: dir=%d, speed=%d", cur_dir, cur_speed);

    /* ============================================================
     * 场景1: 首次启动（当前速度为 0）
     * ============================================================ */
    if (cur_speed == 0)
    {
        ESP_LOGI(TAG, "First start with acceleration");

        motor_set_direction(target_dir);
        motor_current_dir = target_dir;

        /* 阶段1: 低速启动 (30 → 100) */
        for (int s = 30; s < 100 && !motor_abort_ramp; s += 5)
        {
            if (esp_task_wdt_status(NULL) == ESP_OK)
            {
                esp_task_wdt_reset();
            }
            motor_set_speed(s);
            vTaskDelay(pdMS_TO_TICKS(30));
        }

        /* ⭐ 检查中断 */
        if (motor_abort_ramp)
        {
            ESP_LOGW(TAG, "Ramp aborted at stage 1");
            motor_set_speed(0);
            motor_current_speed = 0;

            return;
        }

        /* 阶段2: 加速到目标速度 (100 → target) */
        for (int s = 100; s < target_speed && !motor_abort_ramp; s += 10)
        {
            if (esp_task_wdt_status(NULL) == ESP_OK)
            {
                esp_task_wdt_reset();
            }
            motor_set_speed(s);
            vTaskDelay(pdMS_TO_TICKS(20));
        }

        /* ⭐ 检查中断 */
        if (motor_abort_ramp)
        {
            ESP_LOGW(TAG, "Ramp aborted at stage 2");
            motor_set_speed(0);
            motor_current_speed = 0;

            return;
        }

        /* 设置最终速度 */
        motor_set_speed(target_speed);
        motor_current_speed = target_speed;
        motor_current_dir = target_dir;

        ESP_LOGI(TAG, "First start complete, speed=%d", target_speed);
        return;
    }

    /* ============================================================
     * 场景2: 方向切换（需要先完全停止，再反向加速）
     * ============================================================ */
    if (cur_dir != target_dir)
    {
        ESP_LOGI(TAG, "Direction change: %d -> %d, stopping first...", cur_dir, target_dir);

        /* 阶段1: 减速到 0 */
        while (cur_speed > 0 && !motor_abort_ramp)
        {
            if (esp_task_wdt_status(NULL) == ESP_OK)
            {
                esp_task_wdt_reset();
            }
            cur_speed -= 5;
            if (cur_speed < 0)
            {
                cur_speed = 0;
            }
            motor_set_speed(cur_speed);
            vTaskDelay(pdMS_TO_TICKS(20));
        }

        /* ⭐ 检查中断 */
        if (motor_abort_ramp)
        {
            ESP_LOGW(TAG, "Direction change aborted (during decel)");
            motor_set_speed(0);
            motor_current_speed = 0;

            return;
        }

        /* ⭐ 确保完全停止 */
        motor_set_speed(0);
        motor_current_speed = 0;
        ESP_LOGI(TAG, "Motor stopped, waiting before direction change...");

        vTaskDelay(pdMS_TO_TICKS(200));

        /* ⭐ 再次检查中断（用户可能在等待期间发 STOP） */
        if (motor_abort_ramp)
        {
            ESP_LOGW(TAG, "Direction change aborted (during wait)");
            motor_set_speed(0);
            motor_current_speed = 0;

            return;
        }

        /* 切换方向 */
        ESP_LOGI(TAG, "Switching direction to %d", target_dir);
        motor_set_direction(target_dir);
        motor_current_dir = target_dir;
        vTaskDelay(pdMS_TO_TICKS(100));

        /* ⭐ 强制清除中断标志（关键：确保加速能执行） */
        motor_abort_ramp = false;

        cur_speed = 0;
        ESP_LOGI(TAG, "Accelerating from 0 to %d", target_speed);
    }

    /* ============================================================
     * 场景3: 加速到目标速度（同方向或方向切换后）
     * ============================================================ */
    while (cur_speed < target_speed && !motor_abort_ramp)
    {
        if (esp_task_wdt_status(NULL) == ESP_OK)
        {
            esp_task_wdt_reset();
        }
        cur_speed += 5;
        if (cur_speed > target_speed)
        {
            cur_speed = target_speed;
        }
        motor_set_speed(cur_speed);
        vTaskDelay(pdMS_TO_TICKS(step_ms));
    }

    /* ⭐ 检查中断 */
    if (motor_abort_ramp)
    {
        ESP_LOGW(TAG, "Ramp aborted (during accel)");
        motor_set_speed(0);
        motor_current_speed = 0;

        return;
    }

    /* ============================================================
     * 完成
     * ============================================================ */
    motor_set_speed(target_speed);
    motor_current_speed = target_speed;
    motor_current_dir = target_dir;

    ESP_LOGI(TAG, "Smooth switch complete, speed=%d, dir=%d", target_speed, target_dir);
}

void motor_set_speed(int speed)
{
    if (speed < 0)
        speed = 0;
    if (speed > 1023)
        speed = 1023;

    motor_set_pwm_duty((uint16_t)speed);
    motor_current_speed = speed;
    current_speed = speed; // ⭐ 加上这一行
    if (speed == 0)
    {
        current_speed = 0;
    }
    else
    {
    }

    ESP_LOGD(TAG, "Speed set to: %d", speed);
}

void motor_set_dir(motor_direction_t dir)
{
    motor_set_direction(dir);
    current_dir = dir;
    motor_current_dir = dir;
    ESP_LOGD(TAG, "Direction set to: %s", (dir == MOTOR_FORWARD) ? "FWD" : "REV");
} // bsp_motor.c 中新增一个函数

/**
 * @brief 直接设置速度（不平滑，不停机，用于运行中调速）
 * @param speed 目标速度（0~1023）
 */
void motor_set_speed_direct(uint16_t speed)
{
    if (speed > 1023)
        speed = 1023;

    motor_set_pwm_duty(speed);
    motor_current_speed = speed;
    current_speed = speed;

    if (speed == 0)
    {
    }
    else
    {
    }

    ESP_LOGD(TAG, "Speed changed directly to %d", speed);
}