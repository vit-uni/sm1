/**
 * @file bsp_ir_safety.c
 * @brief 红外安全检测模块 - 测试模式（只打印，不停机）
 */

#include "bsp_ir_safety.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bsp_motor.h"
#undef TAG
#define TAG "IR_SAFETY"

/* ===== 测试模式开关 ===== */
#define IR_TEST_MODE 1 // 1=只打印，不停机；0=检测到障碍物立即停机

/* ===== 静态变量 ===== */
static volatile bool obstacle_detected = false;
static volatile int last_level = -1;
static volatile bool last_obstacle = false;
static ir_safety_stop_cb_t s_stop_cb = NULL; /* 由上层（02_service）注册的联锁动作 */

/* ============================================================================
 * 注册联锁回调（由 02_service 在初始化时调用）
 * ============================================================================ */
void ir_safety_register_stop_cb(ir_safety_stop_cb_t cb)
{
    s_stop_cb = cb;
    ESP_LOGI(TAG, "stop callback %s", cb ? "registered" : "cleared");
}

/* ============================================================================
 * 初始化 GPIO
 * ============================================================================ */
void ir_safety_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << IR_SAFETY_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    last_level = gpio_get_level(IR_SAFETY_GPIO);
    ESP_LOGI(TAG, "IR safety initialized, GPIO=%d, initial level=%d",
             IR_SAFETY_GPIO, last_level);
}

/* ============================================================================
 * 安全检测任务
 * ============================================================================ */

void ir_safety_task(void *param)
{
    ESP_LOGI(TAG, "IR safety task started (test mode=%d)", IR_TEST_MODE);

    while (1)
    {
        int level = gpio_get_level(IR_SAFETY_GPIO);

        /* 电平变化打印：用于确认传感器触发电平（挡手/移开时观察） */
        if (level != last_level)
        {
            ESP_LOGI(TAG, "level changed: %d -> %d", last_level, level);
            last_level = level;
        }

        bool is_obstacle = (level == 1);
        if (is_obstacle && !last_obstacle)
        {
            obstacle_detected = true;
            ESP_LOGW(TAG, "⚠️ Obstacle detected (level=1)");
#if !IR_TEST_MODE
            motor_emergency_stop();
            if (s_stop_cb)
            {
                s_stop_cb();
            }
#endif
        }
        else if (!is_obstacle)
        {
            obstacle_detected = false;
            if (last_obstacle)
            {
                ESP_LOGI(TAG, "✅ Obstacle cleared (level=0)");
            }
        }
        last_obstacle = is_obstacle;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
/* ============================================================================
 * 启动任务
 * ============================================================================ */
void ir_safety_start_task(void)
{
    xTaskCreate(ir_safety_task, "IR Safety", 3 * 1024, NULL, 4, NULL);
}

/* ============================================================================
 * 查询接口
 * ============================================================================ */
bool ir_safety_is_obstacle(void)
{
    return obstacle_detected;
}

int ir_safety_get_level(void)
{
    return gpio_get_level(IR_SAFETY_GPIO);
}