/**
 * @file test.c
 * @brief AB 循环测试模块实现
 * @author ESP32 Team
 * @date 2024-2025
 *
 * 运动轨迹：
 *   原点 --前进5s--> A点 --后退5s--> 原点 --前进5s--> A点 ...
 *   （无限循环，直到收到 STOP 指令）
 *   注意：行程由时间控制，不依赖霍尔计数
 */

#include "test.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor.h"
#include "ir_safety.h"

/*==============================================================================
 * 私有宏定义
 *============================================================================*/

#undef TAG
#define TAG "TEST_AB"

/*==============================================================================
 * 私有变量
 *============================================================================*/

/** 当前状态 */
static volatile test_ab_state_t current_state = TEST_AB_IDLE;

/** 是否已配置 */
static volatile bool is_configured = false;

/** 是否正在运行 */
static volatile bool is_running = false;

/** 循环计数 */
static volatile uint32_t loop_count = 0;

/** 当前速度 */
static volatile uint16_t current_speed = TEST_AB_DEFAULT_SPEED;

/** 任务句柄 */
static TaskHandle_t test_task_handle = NULL;

/*==============================================================================
 * 私有函数
 *============================================================================*/

/**
 * @brief 等待指定时间（可被停止打断）
 * @param ms 等待毫秒数
 * @return true=等待完成, false=被停止打断
 */
static bool test_ab_wait(uint32_t ms)
{
    uint32_t elapsed = 0;
    const uint32_t step = 100; // 每 100ms 检查一次

    while (elapsed < ms)
    {
        if (!is_running)
        {
            return false;
        }
#if TEST_AB_IR_STOP_ENABLED
        if (ir_safety_is_obstacle())
        {
            ESP_LOGW(TAG, "Obstacle detected, abort wait");
            is_running = false;
            current_state = TEST_AB_STOPPING;
            return false;
        }
#endif
        if (esp_task_wdt_status(NULL) == ESP_OK)
        {
            esp_task_wdt_reset();
        }
        vTaskDelay(pdMS_TO_TICKS(step));
        elapsed += step;
    }
    return true;
}

/**
 * @brief 状态切换
 */
static void test_ab_set_state(test_ab_state_t new_state)
{
    current_state = new_state;

    const char *name = "UNKNOWN";
    switch (new_state)
    {
    case TEST_AB_IDLE:
        name = "IDLE";
        break;
    case TEST_AB_FORWARD:
        name = "FORWARD";
        break;
    case TEST_AB_BACKWARD:
        name = "BACKWARD";
        break;
    case TEST_AB_STOPPING:
        name = "STOPPING";
        break;
    }

    ESP_LOGI(TAG, "State: %s", name);
}

/*==============================================================================
 * 公共函数实现
 *============================================================================*/

bool test_ab_configure(uint16_t speed)
{
    if (is_running)
    {
        ESP_LOGW(TAG, "Cannot configure while running, stopping first...");
        test_ab_stop();
    }

    current_speed = (speed == 0) ? TEST_AB_DEFAULT_SPEED : speed;
    is_configured = true;
    current_state = TEST_AB_IDLE;

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "TEST_AB mode CONFIGURED");
    ESP_LOGI(TAG, "  Speed: %d", current_speed);
    ESP_LOGI(TAG, "  Move time: %lu ms (forward & backward)", TEST_AB_MOVE_MS);
    ESP_LOGI(TAG, "  Path: Origin <-> A (infinite loop)");
    ESP_LOGI(TAG, "  Waiting for START command...");
    ESP_LOGI(TAG, "========================================");

    return true;
}

bool test_ab_start(void)
{
    // 检查是否已配置
    if (!is_configured)
    {
        ESP_LOGE(TAG, "TEST_AB not configured! Send config command first.");
        return false;
    }

    // 检查是否已在运行
    if (is_running)
    {
        ESP_LOGW(TAG, "TEST_AB already running");
        return false;
    }

    loop_count = 0;
    is_running = true;

    // 如果任务不存在，创建任务
    if (test_task_handle == NULL)
    {
        BaseType_t ret = xTaskCreate(test_ab_task, "test_ab", 4096, NULL, 3, &test_task_handle);

        if (ret != pdPASS)
        {
            ESP_LOGE(TAG, "Failed to create test task");
            is_running = false;
            return false;
        }
        ESP_LOGI(TAG, "Test AB task created");
    }
    else
    {
        // 任务已存在，通知唤醒
        xTaskNotifyGive(test_task_handle);
    }

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "TEST_AB START");
    ESP_LOGI(TAG, "  Speed: %d", current_speed);
    ESP_LOGI(TAG, "  Loop: Origin <-> A (infinite)");
    ESP_LOGI(TAG, "========================================");

    return true;
}

void test_ab_stop(void)
{
    ESP_LOGW(TAG, ">>> test_ab_stop() CALLED! <<<"); // ⭐ 加这行

    if (!is_running && current_state == TEST_AB_IDLE)
    {
        ESP_LOGW(TAG, "TEST_AB not running");
        return;
    }

    ESP_LOGI(TAG, "TEST_AB STOP command received");
    is_running = false;
    current_state = TEST_AB_STOPPING;

    // 立即停止电机
    motor_stop();

    ESP_LOGI(TAG, "TEST_AB stopped (loops: %lu)", loop_count);
}

bool test_ab_is_configured(void) { return is_configured; }

bool test_ab_is_running(void)
{
    ESP_LOGW(TAG, "test_ab_is_running() called, is_running=%d", is_running); // ⭐ 加这行
    return is_running;
}

void test_ab_clear_config(void)
{
    if (is_running)
    {
        test_ab_stop();
    }

    is_configured = false;
    current_speed = TEST_AB_DEFAULT_SPEED;
    current_state = TEST_AB_IDLE;

    ESP_LOGI(TAG, "TEST_AB config cleared");
}

test_ab_state_t test_ab_get_state(void) { return current_state; }

const char *test_ab_get_state_name(void)
{
    switch (current_state)
    {
    case TEST_AB_IDLE:
        return "IDLE";
    case TEST_AB_FORWARD:
        return "FORWARD";
    case TEST_AB_BACKWARD:
        return "BACKWARD";
    case TEST_AB_STOPPING:
        return "STOPPING";
    default:
        return "UNKNOWN";
    }
}

uint32_t test_ab_get_loop_count(void) { return loop_count; }

uint16_t test_ab_get_speed(void) { return current_speed; }

/**
 * @brief 设置 TEST_AB 运行速度（运行中调速）
 * @param speed 目标速度
 */
void test_ab_set_speed(uint16_t speed)
{
    if (speed == 0)
    {
        speed = TEST_AB_DEFAULT_SPEED;
    }

    current_speed = speed;
    motor_set_speed_direct(speed); // ⭐ 立即改 PWM

    ESP_LOGI(TAG, "TEST_AB speed changed to %d", speed);
}

/*==============================================================================
 * 主任务实现
 *============================================================================*/

void test_ab_task(void *arg)
{
    // ⭐ 注册到看门狗
    esp_err_t err = esp_task_wdt_add(NULL);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "Task added to WDT");
    }
    else if (err == ESP_ERR_INVALID_STATE)
    {
        ESP_LOGW(TAG, "Task already in WDT");
    }
    else
    {
        ESP_LOGE(TAG, "Failed to add to WDT: %d", err);
    }
    ESP_LOGI(TAG, "Test AB task started, waiting for START command...");

    while (1)
    {

        /* ⭐ 每次循环喂狗 */
        if (esp_task_wdt_status(NULL) == ESP_OK)
        {
            esp_task_wdt_reset();
        }
        // ============================================================
        // 等待 START 信号
        // ============================================================
        if (!is_running)
        {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));

            if (!is_running)
            {
                continue;
            }
        }

        ESP_LOGI(TAG, ">>> TEST_AB running <<<");
        ESP_LOGI(TAG, "Path: Origin --forward %lums--> A --backward %lums--> Origin", TEST_AB_MOVE_MS, TEST_AB_MOVE_MS);

        // ============================================================
        // 无限循环：原点 → A → 原点
        // ============================================================
        while (is_running)
        {
            esp_task_wdt_reset();
            loop_count++;
            ESP_LOGI(TAG, "===== Loop %lu =====", loop_count);

            // ---------- 原点 → A（前进 5s）----------
            test_ab_set_state(TEST_AB_FORWARD);
            ESP_LOGI(TAG, "[Loop %lu] FORWARD: Origin -> A (%lu ms)", loop_count, TEST_AB_MOVE_MS);

            motor_control(MOTOR_FORWARD, current_speed);

            if (!test_ab_wait(TEST_AB_MOVE_MS))
            {
                ESP_LOGW(TAG, "Interrupted during forward");
                break;
            }

            ESP_LOGI(TAG, "[Loop %lu] Reached A point", loop_count);

            if (!is_running)
                break;

            // ---------- A → 原点（后退 5s）----------
            test_ab_set_state(TEST_AB_BACKWARD);
            ESP_LOGI(TAG, "[Loop %lu] BACKWARD: A -> Origin (%lu ms)", loop_count, TEST_AB_MOVE_MS);

            motor_control(MOTOR_BACKWARD, current_speed);

            if (!test_ab_wait(TEST_AB_MOVE_MS))
            {
                ESP_LOGW(TAG, "Interrupted during backward");
                break;
            }

            ESP_LOGI(TAG, "[Loop %lu] Back to Origin", loop_count);
        }

        // ============================================================
        // 清理
        // ============================================================
        motor_stop();
        is_running = false;
        current_state = TEST_AB_IDLE;

        ESP_LOGI(TAG, ">>> TEST_AB finished <<<");
        ESP_LOGI(TAG, "Total loops: %lu", loop_count);
        ESP_LOGI(TAG, "Waiting for next START command...");
    }
}
