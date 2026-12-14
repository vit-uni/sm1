/**
 * @file test_ab.c
 * @brief AB 循环测试模块实现
 * @author ESP32 Team
 * @date 2024-2025
 *
 * 运动轨迹：
 *   原点 --前进4s--> A点 --后退4s--> 原点 --前进4s--> A点 ...
 *   （无限循环，直到收到 STOP 指令）
 *   注意：行程由时间控制，不依赖霍尔计数
 */

#include "test_ab.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bsp_motor.h"
#include "bsp_ir_safety.h"
#include "bsp_sensor.h"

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

        /* 每 100ms 按 current_speed 刷新 PWM：
         * 运行中调速立即生效，且不会被其它模块残留的 PWM 覆盖 */
        motor_set_speed_direct(current_speed);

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

            // ---------- 原点 → A（前进 4s）----------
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

            // ---------- A → 原点（后退 4s）----------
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

        /* 不要无条件写 is_running = false：
         * 用户可能在任务退出途中又发了 START，这里会把新请求覆盖掉，
         * 表现为"蓝牙有应答但电机不动"。只在确实停止时复位状态。 */
        if (!is_running)
            current_state = TEST_AB_IDLE;

        ESP_LOGI(TAG, ">>> TEST_AB finished <<<");
        ESP_LOGI(TAG, "Total loops: %lu", loop_count);
        ESP_LOGI(TAG, "Waiting for next START command...");
    }
}

/*==============================================================================
 * 霍尔行程测试
 *
 * 目的：验证霍尔计数是否正常，以及"按脉冲数行进"能否停准。
 * 用法：指定方向 + 目标脉冲数，电机以低速运行，霍尔计数达到目标即停。
 *   走到目标      -> DONE，打印实际脉冲/耗时
 *   30s 没到目标  -> TIMEOUT，说明霍尔没脉冲或电机没转
 *============================================================================*/
#undef TAG
#define TAG "HALL_TRAVEL"

#define HALL_TRAVEL_TIMEOUT_MS 30000
#define HALL_TRAVEL_SPEED      SPEED_LOW
#define HALL_TRAVEL_POLL_MS    10

static volatile bool s_ht_running = false;
static volatile bool s_ht_forward = true;
static volatile uint32_t s_ht_target = 0;
static volatile int32_t s_ht_start_count = 0;
static volatile TickType_t s_ht_t0 = 0;
static TaskHandle_t s_ht_task = NULL;

static void hall_travel_task(void *arg)
{
    (void)arg;

    while (1)
    {
        if (!s_ht_running)
        {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }

        int32_t moved = sensor_get_count() - s_ht_start_count;
        if (moved < 0)
            moved = -moved;

        uint32_t elapsed_ms = (uint32_t)(xTaskGetTickCount() - s_ht_t0) * portTICK_PERIOD_MS;
        bool done = ((uint32_t)moved >= s_ht_target);
        bool timeout = (elapsed_ms >= HALL_TRAVEL_TIMEOUT_MS);

        if (done || timeout)
        {
            motor_stop();
            s_ht_running = false;

            ESP_LOGI(TAG, "%s: %s target=%lu, actual=%ld, %lu ms",
                     s_ht_forward ? "FWD" : "REV",
                     done ? "DONE" : "TIMEOUT",
                     (unsigned long)s_ht_target, (long)moved,
                     (unsigned long)elapsed_ms);

            if (timeout && moved == 0)
                ESP_LOGE(TAG, "霍尔无脉冲：检查 HA/HB/HC 接线、供电、磁铁");
        }

        vTaskDelay(pdMS_TO_TICKS(HALL_TRAVEL_POLL_MS));
    }
}

int test_hall_travel_start(uint32_t pulses, bool forward)
{
    if (pulses == 0)
    {
        ESP_LOGW(TAG, "rejected: pulses=0");
        return -1;
    }

    if (s_ht_running)
    {
        ESP_LOGW(TAG, "busy, stop it first");
        return -1;
    }

    s_ht_forward = forward;
    s_ht_target = pulses;
    s_ht_start_count = sensor_get_count();
    s_ht_t0 = xTaskGetTickCount();
    s_ht_running = true;

    motor_control(forward ? MOTOR_FORWARD : MOTOR_BACKWARD, HALL_TRAVEL_SPEED);

    if (s_ht_task == NULL)
        xTaskCreate(hall_travel_task, "hall_travel", 2560, NULL, 3, &s_ht_task);
    else
        xTaskNotifyGive(s_ht_task);

    ESP_LOGI(TAG, "start: %s %lu pulses @ speed %d (1 pulse = %.2f cm)",
             forward ? "FWD" : "REV", (unsigned long)pulses,
             HALL_TRAVEL_SPEED, 1.0f / PULSES_PER_CM);
    return 0;
}

void test_hall_travel_stop(void)
{
    if (s_ht_running)
    {
        s_ht_running = false;
        motor_stop();
        ESP_LOGW(TAG, "stopped by command");
    }
}

bool test_hall_travel_is_running(void)
{
    return s_ht_running;
}
