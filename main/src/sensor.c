/**
 * @file sensor.c
 * @brief 霍尔传感器实现 - 支持脉冲计数 + 圈数计数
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

// TEST 标定测试相关变量
#define HALL_CAL_MAX_RECORDS 256
static volatile bool g_hall_cal_enable = false; // 标定模式开关
static volatile uint32_t g_hall_cal_count = 0;  // 标定记录计数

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
 * 有效状态: 1, 3, 2, 6, 4, 5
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
        // 完成一个正向循环: 5 → 1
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
        // 完成一个反向循环: 3 → 1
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
        // TEST 标定模式下，打印详细状态（HA/HB/HC）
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
        else
        {
            // 正常模式下，只打印状态变化
            ESP_EARLY_LOGI(TAG, "HA=%d HB=%d HC=%d | State: %d -> %d",
                           (new_state >> 0) & 1, // HA
                           (new_state >> 1) & 1, // HB
                           (new_state >> 2) & 1, // HC
                           last_state,
                           new_state);
        }

        hall_direction_check(last_state, new_state);
        hall_count++;
        last_state = new_state;
    }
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
}

uint8_t sensor_get_hall_state(void)
{
    return sensor_read_state();
}

/*==============================================================================
 * 脉冲计数
 *============================================================================*/
int32_t sensor_get_count(void)
{
    return hall_count;
}

void sensor_clear_count(void)
{
    hall_count = 0;
}

/*==============================================================================
 * 方向
 *============================================================================*/
hall_direction_t sensor_get_direction(void)
{
    return direction;
}

/*==============================================================================
 * 圈数计数
 *============================================================================*/
int32_t sensor_get_forward_cycles(void)
{
    return forward_cycles;
}

int32_t sensor_get_reverse_cycles(void)
{
    return reverse_cycles;
}

int32_t sensor_get_net_cycles(void)
{
    return net_cycles;
}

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
 * 调试
 *============================================================================*/
void sensor_print_hall_level(void)
{
    ESP_LOGI(TAG, "HA=%d HB=%d HC=%d | count=%ld | fwd=%ld rev=%ld net=%ld",
             gpio_get_level(HALL_A_GPIO),
             gpio_get_level(HALL_B_GPIO),
             gpio_get_level(HALL_C_GPIO),
             hall_count,
             forward_cycles,
             reverse_cycles,
             net_cycles);
}

/*==============================================================================
 * 霍尔标定测试函数
 *============================================================================*/

// TEST 启动霍尔标定模式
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

// TEST 停止霍尔标定模式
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

// TEST 打印当前霍尔状态（手动调用）
void hall_cal_print_current(void)
{
    uint8_t state = sensor_read_state();
    ESP_LOGI(TAG, "当前状态: HA=%d HB=%d HC=%d | State=%d",
             (state >> 0) & 1,
             (state >> 1) & 1,
             (state >> 2) & 1,
             state);
}