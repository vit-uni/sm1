/**
 * @file sensor.c
 * @brief 霍尔传感器实现 - 脉冲计数 + 圈数计数 + 转速计算 + 标定
 */

#include "sensor.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#undef TAG
#define TAG "SENSOR"

/*==============================================================================
 * 静态变量
 *============================================================================*/
static volatile int32_t hall_count = 0;     // 总脉冲数
static volatile int32_t forward_cycles = 0; // 正向完整循环次数
static volatile int32_t reverse_cycles = 0; // 反向完整循环次数
static volatile int32_t net_cycles = 0;     // 净循环次数 (正向 - 反向)

static volatile uint8_t last_state = 0;
static volatile hall_direction_t direction = HALL_DIR_UNKNOWN;

/* ===== 转速计算相关 ===== */
static volatile int32_t last_count_for_rpm = 0;
static volatile float current_rpm = 0.0f;
static esp_timer_handle_t rpm_timer = NULL;

/* ===== 标定测试相关 ===== */
static volatile bool g_hall_cal_enable = false;
static volatile uint32_t g_hall_cal_count = 0;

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
    if (gpio_get_level(HALL_A_GPIO))
        state |= 0x01;
    if (gpio_get_level(HALL_B_GPIO))
        state |= 0x02;
    if (gpio_get_level(HALL_C_GPIO))
        state |= 0x04;
    return state;
}

/**
 * @brief 方向检测 + 循环计数
 * @param old_state 上一个状态
 * @param new_state 当前状态
 *
 * 注意：以下序列是"假设值"，必须用标定模式实测确认！
 * 正向序列: 1 → 3 → 2 → 6 → 4 → 5 → 1
 * 反向序列: 1 → 5 → 4 → 6 → 2 → 3 → 1
 */
static inline void IRAM_ATTR hall_direction_check(uint8_t old_state, uint8_t new_state)
{
    // ===== 正向检测 =====
    if ((old_state == 1 && new_state == 3) ||
        (old_state == 3 && new_state == 2) ||
        (old_state == 2 && new_state == 6) ||
        (old_state == 6 && new_state == 4) ||
        (old_state == 4 && new_state == 5) ||
        (old_state == 5 && new_state == 1))
    {
        direction = HALL_DIR_FORWARD;
        if (old_state == 5 && new_state == 1)
        {
            forward_cycles++;
            net_cycles++;
        }
    }
    // ===== 反向检测 =====
    else if ((old_state == 1 && new_state == 5) ||
             (old_state == 5 && new_state == 4) ||
             (old_state == 4 && new_state == 6) ||
             (old_state == 6 && new_state == 2) ||
             (old_state == 2 && new_state == 3) ||
             (old_state == 3 && new_state == 1))
    {
        direction = HALL_DIR_REVERSE;
        if (old_state == 3 && new_state == 1)
        {
            reverse_cycles++;
            net_cycles--;
        }
    }
}

/*==============================================================================
 * GPIO 中断服务函数
 *============================================================================*/
static void IRAM_ATTR hall_isr(void *arg)
{
    uint8_t new_state = sensor_read_state();

    // 忽略无效状态 (全0或全7)
    if (new_state == 0x00 || new_state == 0x07)
    {
        return;
    }

    // 状态变化 → 处理
    if (new_state != last_state)
    {
        // 标定模式下才打印，正常模式不打印（避免拖慢中断）
        if (g_hall_cal_enable)
        {
            ESP_EARLY_LOGI(TAG, "[%3lu] HA=%d HB=%d HC=%d | State: %d -> %d",
                           g_hall_cal_count,
                           (new_state >> 0) & 1,
                           (new_state >> 1) & 1,
                           (new_state >> 2) & 1,
                           last_state,
                           new_state);
            g_hall_cal_count++;
        }

        hall_direction_check(last_state, new_state);
        hall_count++;
        last_state = new_state;
    }
}

/*==============================================================================
 * 转速计算定时器回调（每 50ms 一次）
 *============================================================================*/
static void rpm_timer_callback(void *arg)
{
    int32_t now = hall_count;
    int32_t delta = now - last_count_for_rpm;
    last_count_for_rpm = now;

    // 50ms 内跳变 delta 次
    // 每电周期 6 个跳变，机械一圈 = 6 × 极对数 个跳变
    // RPM = (delta / (6 × 极对数)) × (60000 / 50)
    current_rpm = ((float)delta / (6.0f * MOTOR_POLE_PAIRS)) * 1200.0f;
}

/*==============================================================================
 * 公共函数实现
 *============================================================================*/

void sensor_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = ((1ULL << HALL_A_GPIO) | (1ULL << HALL_B_GPIO) | (1ULL << HALL_C_GPIO)),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE};
    gpio_config(&io_conf);

    gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    gpio_isr_handler_add(HALL_A_GPIO, hall_isr, NULL);
    gpio_isr_handler_add(HALL_B_GPIO, hall_isr, NULL);
    gpio_isr_handler_add(HALL_C_GPIO, hall_isr, NULL);

    last_state = sensor_read_state();
    ESP_LOGI(TAG, "Hall sensor initialized, state=%d", last_state);

    sensor_start_rpm_timer();
}

uint8_t sensor_get_hall_state(void)
{
    return sensor_read_state();
}

/*==============================================================================
 * 脉冲计数
 *============================================================================*/
int32_t sensor_get_count(void) { return hall_count; }
void sensor_clear_count(void) { hall_count = 0; }

/*==============================================================================
 * 方向
 *============================================================================*/
hall_direction_t sensor_get_direction(void) { return direction; }

/*==============================================================================
 * 圈数计数
 *============================================================================*/
int32_t sensor_get_forward_cycles(void) { return forward_cycles; }
int32_t sensor_get_reverse_cycles(void) { return reverse_cycles; }
int32_t sensor_get_net_cycles(void) { return net_cycles; }

void sensor_clear_all(void)
{
    hall_count = 0;
    forward_cycles = 0;
    reverse_cycles = 0;
    net_cycles = 0;
    direction = HALL_DIR_UNKNOWN;
    ESP_LOGI(TAG, "All counters cleared");
}

/*==============================================================================
 * 转速
 *============================================================================*/
void sensor_start_rpm_timer(void)
{
    const esp_timer_create_args_t args = {
        .callback = rpm_timer_callback,
        .name = "rpm_timer"};
    esp_timer_create(&args, &rpm_timer);
    esp_timer_start_periodic(rpm_timer, 50000); // 50ms
}

float sensor_get_rpm(void)
{
    return current_rpm;
}

/*==============================================================================
 * 调试
 *============================================================================*/
void sensor_print_hall_level(void)
{
    ESP_LOGI(TAG, "HA=%d HB=%d HC=%d | count=%ld | fwd=%ld rev=%ld net=%ld | rpm=%.1f",
             gpio_get_level(HALL_A_GPIO),
             gpio_get_level(HALL_B_GPIO),
             gpio_get_level(HALL_C_GPIO),
             hall_count,
             forward_cycles,
             reverse_cycles,
             net_cycles,
             current_rpm);
}

/*==============================================================================
 * 霍尔标定测试函数
 *============================================================================*/

void hall_cal_start(void)
{
    g_hall_cal_enable = true;
    g_hall_cal_count = 0;
    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "🔧 霍尔标定模式已启动");
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "请用磁铁绕三个霍尔传感器转一圈");
    ESP_LOGI(TAG, "观察串口输出，记录完整序列");
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "");
}

void hall_cal_stop(void)
{
    g_hall_cal_enable = false;
    ESP_LOGI(TAG, "");
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "🔧 霍尔标定模式已停止");
    ESP_LOGI(TAG, "共记录 %lu 个状态变化", g_hall_cal_count);
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "");
}

void hall_cal_print_current(void)
{
    uint8_t state = sensor_read_state();
    ESP_LOGI(TAG, "当前状态: HA=%d HB=%d HC=%d | State=%d",
             (state >> 0) & 1,
             (state >> 1) & 1,
             (state >> 2) & 1,
             state);
}