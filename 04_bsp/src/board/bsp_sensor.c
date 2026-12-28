/**
 * @file bsp_sensor.c
 * @brief 霍尔传感器实现 - 脉冲计数 + 方向判断 + 转速计算
 *
 * 设计要点：
 *  1. hall_count 单调递增、永不清零；运动层只用"差值"，避免清零与中断竞争
 *  2. 方向判断同时支持 1→2→4→1（单极对）与 1→3→2→6→4→5→1（三极对）
 *  3. RPM 除数为 HALL_PULSES_PER_REV（磁环在轮轴），不再乘电机极对数
 *  4. ISR 内不打印，由任务轮询输出状态变化
 */

#include "bsp_sensor.h"
#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#undef TAG
#define TAG "SENSOR"

#define RPM_STOP_TIMEOUT_US 1500000 /* 1.5s 无脉冲视为停转 */

/*==============================================================================
 * 静态变量
 *============================================================================*/
static volatile int32_t s_hall_count = 0; /* 总脉冲数（单调递增，永不清零） */
static volatile uint8_t s_last_state = 0;
static volatile hall_direction_t s_direction = HALL_DIR_UNKNOWN;

/* ===== 转速计算相关（按脉冲周期测速） ===== */
static volatile int64_t s_last_pulse_us = 0;   /* 最近一次跳变时刻 */
static volatile int32_t s_pulse_period_us = 0; /* 最近一次跳变间隔 */
static volatile float s_current_rpm = 0.0f;
static esp_timer_handle_t s_rpm_timer = NULL;

/*==============================================================================
 * 私有函数
 *============================================================================*/

/**
 * @brief 读取霍尔状态 (一次性读取三个引脚)
 * @note 有磁 = 高电平 = 1，无磁 = 低电平 = 0
 */
static uint8_t IRAM_ATTR sensor_read_state(void)
{
    uint8_t state = 0;
    if (gpio_get_level(BOARD_HALL_A_GPIO))
        state |= 0x01;
    if (gpio_get_level(BOARD_HALL_B_GPIO))
        state |= 0x02;
    if (gpio_get_level(BOARD_HALL_C_GPIO))
        state |= 0x04;
    return state;
}

/* 状态跳变方向表：dir_tbl[from][to]
 *  +1 : 1→3→2→6→4→5→1（三极对 120°）或 1→2→4→1（单极对）
 *  -1 : 上述序列的反向
 *   0 : 非法跳变（含 0/7 的进出）
 * 放 DRAM：ISR 带 IRAM 标志，flash cache 关闭时也能安全访问
 */
static const int8_t dir_tbl[8][8] DRAM_ATTR = {
    /*  to:  0   1   2   3   4   5   6   7 */
    [0] = {0, 0, 0, 0, 0, 0, 0, 0},
    [1] = {0, 0, 1, 1, -1, -1, 0, 0},
    [2] = {0, -1, 0, -1, 1, 0, 1, 0},
    [3] = {0, -1, 1, 0, 0, 0, 0, 0},
    [4] = {0, 1, -1, 0, 0, 1, -1, 0},
    [5] = {0, 1, 0, 0, -1, 0, 0, 0},
    [6] = {0, 0, -1, 0, 1, 0, 0, 0},
    [7] = {0, 0, 0, 0, 0, 0, 0, 0},
};

/**
 * @brief 单个状态跳变的方向
 * @return +1 正向, -1 反向, 0 非法/丢步跳变
 */
static inline int8_t IRAM_ATTR hall_transition_dir(uint8_t from, uint8_t to)
{
    return dir_tbl[from & 0x07][to & 0x07];
}

/*==============================================================================
 * GPIO 中断服务函数
 *============================================================================*/
static void IRAM_ATTR hall_isr(void *arg)
{
    (void)arg;
    uint8_t new_state = sensor_read_state();

    /* 状态没变 → 忽略（多引脚同时触发时会出现） */
    if (new_state == s_last_state)
        return;

    uint8_t old_state = s_last_state;
    s_last_state = new_state;

    /* 用脉冲周期测速（6 脉冲/圈时 50ms 窗口量化太粗） */
    int64_t now_us = esp_timer_get_time();
    if (s_last_pulse_us != 0)
    {
        int32_t dt = (int32_t)(now_us - s_last_pulse_us);
        if (dt > 200 && dt < 3000000)
            s_pulse_period_us = dt;
    }
    s_last_pulse_us = now_us;

    /* 忽略无效状态 (全0或全7)：不计数、不判方向 */
    if (new_state == 0x00 || new_state == 0x07)
        return;

    int8_t d = hall_transition_dir(old_state, new_state);
    if (d > 0)
        s_direction = HALL_DIR_FORWARD;
    else if (d < 0)
        s_direction = HALL_DIR_REVERSE;

    s_hall_count++;
}

/*==============================================================================
 * 转速计算定时器回调（每 50ms 一次）
 *============================================================================*/
static void rpm_timer_callback(void *arg)
{
    (void)arg;
    int64_t now = esp_timer_get_time();
    int64_t last = s_last_pulse_us;
    int32_t period = s_pulse_period_us;

    if (last == 0 || period <= 0 || (now - last) > RPM_STOP_TIMEOUT_US)
    {
        s_current_rpm = 0.0f;
        return;
    }

    /* 轮速 rpm = 60s / (脉冲周期 × 每圈脉冲数) */
    s_current_rpm = 60000000.0f / ((float)period * (float)HALL_PULSES_PER_REV);
}

/*==============================================================================
 * 霍尔触发打印任务（轮询状态变化）
 *============================================================================*/
static void hall_monitor_task(void *arg)
{
    (void)arg;
    uint8_t last_bits = sensor_read_state();

    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(10));

        int32_t count = s_hall_count;
        uint8_t bits = sensor_read_state();
        uint8_t diff = bits ^ last_bits;

        if (diff != 0)
        {
            const char *dir_s = (s_direction == HALL_DIR_FORWARD) ? "FWD"
                                : (s_direction == HALL_DIR_REVERSE) ? "REV" : "?";
            /* 哪一路变化就单独打印哪一路 */
            if (diff & 0x01)
            {
                ESP_LOGI(TAG, "HALL_A %s (A=%d B=%d C=%d) count=%ld dir=%s",
                         (bits & 0x01) ? "HIGH" : "LOW",
                         (bits & 0x01) ? 1 : 0, (bits & 0x02) ? 1 : 0, (bits & 0x04) ? 1 : 0,
                         (long)count, dir_s);
            }
            if (diff & 0x02)
            {
                ESP_LOGI(TAG, "HALL_B %s (A=%d B=%d C=%d) count=%ld dir=%s",
                         (bits & 0x02) ? "HIGH" : "LOW",
                         (bits & 0x01) ? 1 : 0, (bits & 0x02) ? 1 : 0, (bits & 0x04) ? 1 : 0,
                         (long)count, dir_s);
            }
            if (diff & 0x04)
            {
                ESP_LOGI(TAG, "HALL_C %s (A=%d B=%d C=%d) count=%ld dir=%s",
                         (bits & 0x04) ? "HIGH" : "LOW",
                         (bits & 0x01) ? 1 : 0, (bits & 0x02) ? 1 : 0, (bits & 0x04) ? 1 : 0,
                         (long)count, dir_s);
            }
            last_bits = bits;
        }
    }
}

/*==============================================================================
 * 转速定时器启动
 *============================================================================*/
static void sensor_start_rpm_timer(void)
{
    if (s_rpm_timer != NULL)
        return;

    const esp_timer_create_args_t args = {
        .callback = rpm_timer_callback,
        .name = "rpm_timer"};
    esp_timer_create(&args, &s_rpm_timer);
    esp_timer_start_periodic(s_rpm_timer, 50000); /* 50ms */
}

/*==============================================================================
 * 公共函数实现
 *============================================================================*/

void sensor_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = ((1ULL << BOARD_HALL_A_GPIO) | (1ULL << BOARD_HALL_B_GPIO) |
                         (1ULL << BOARD_HALL_C_GPIO)),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE};
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    esp_err_t err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        ESP_LOGE(TAG, "isr service install failed: %d", err);

    gpio_isr_handler_add(BOARD_HALL_A_GPIO, hall_isr, NULL);
    gpio_isr_handler_add(BOARD_HALL_B_GPIO, hall_isr, NULL);
    gpio_isr_handler_add(BOARD_HALL_C_GPIO, hall_isr, NULL);

    s_last_state = sensor_read_state();
    s_last_pulse_us = 0;
    ESP_LOGI(TAG, "Hall sensor initialized, state=%d", s_last_state);

    sensor_start_rpm_timer();

    /* 霍尔触发打印任务：ISR 内不打印，由任务轮询输出 */
    xTaskCreate(hall_monitor_task, "hall_mon", 3072, NULL, 3, NULL);
}

int32_t sensor_get_count(void)
{
    return s_hall_count;
}

hall_direction_t sensor_get_direction(void)
{
    return s_direction;
}

float sensor_get_rpm(void)
{
    return s_current_rpm;
}
