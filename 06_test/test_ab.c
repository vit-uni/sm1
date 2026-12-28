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
 * @brief 等待霍尔脉冲数达到目标（可被停止/超时打断）
 * @param target     目标脉冲数
 * @param timeout_ms 超时时间（ms）
 * @param out_actual 实际脉冲数（可传 NULL）
 * @param out_ms     实际耗时（可传 NULL）
 * @return true=达到目标, false=被停止/超时/障碍物打断（电机已停）
 */
static bool test_ab_wait_pulses(uint32_t target, uint32_t timeout_ms,
                                uint32_t *out_actual, uint32_t *out_ms)
{
    int32_t start_count = sensor_get_count();
    TickType_t t0 = xTaskGetTickCount();
    uint32_t elapsed_ms = 0;
    uint32_t last_speed_ms = 0;
    int32_t moved = 0;

    while (1)
    {
        if (!is_running)
        {
            motor_stop();
            if (out_actual)
                *out_actual = (uint32_t)((moved < 0) ? -moved : moved);
            if (out_ms)
                *out_ms = elapsed_ms;
            return false;
        }
#if TEST_AB_IR_STOP_ENABLED
        if (ir_safety_is_obstacle())
        {
            ESP_LOGW(TAG, "Obstacle detected, abort pulse move");
            is_running = false;
            current_state = TEST_AB_STOPPING;
            motor_stop();
            if (out_actual)
                *out_actual = (uint32_t)((moved < 0) ? -moved : moved);
            if (out_ms)
                *out_ms = elapsed_ms;
            return false;
        }
#endif
        if (esp_task_wdt_status(NULL) == ESP_OK)
        {
            esp_task_wdt_reset();
        }

        elapsed_ms = (uint32_t)(xTaskGetTickCount() - t0) * portTICK_PERIOD_MS;

        /* 每 50ms 按 current_speed 刷新 PWM：运行中调速立即生效 */
        if (elapsed_ms - last_speed_ms >= 50)
        {
            motor_set_speed_direct(current_speed);
            last_speed_ms = elapsed_ms;
        }

        moved = sensor_get_count() - start_count;
        if (moved < 0)
            moved = -moved;

        if ((uint32_t)moved >= target)
        {
            motor_stop();
            if (out_actual)
                *out_actual = (uint32_t)moved;
            if (out_ms)
                *out_ms = elapsed_ms;
            return true;
        }

        if (elapsed_ms >= timeout_ms)
        {
            motor_stop();
            if (out_actual)
                *out_actual = (uint32_t)moved;
            if (out_ms)
                *out_ms = elapsed_ms;
            return false;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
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
    ESP_LOGI(TAG, "  Pulses: forward %d, backward %d (hall sensor)",
             TEST_AB_FWD_PULSES, TEST_AB_REV_PULSES);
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
        ESP_LOGI(TAG, "Path: Origin --forward %d pulses--> A --backward %d pulses--> Origin",
                 TEST_AB_FWD_PULSES, TEST_AB_REV_PULSES);

        // ============================================================
        // 无限循环：原点 → A（前进 10 脉冲）→ 原点（后退 10 脉冲）
        // ============================================================
        while (is_running)
        {
            esp_task_wdt_reset();
            loop_count++;
            ESP_LOGI(TAG, "===== Loop %lu =====", loop_count);

            uint32_t actual = 0;
            uint32_t ms = 0;

            // ---------- 原点 → A（前进 10 脉冲）----------
            test_ab_set_state(TEST_AB_FORWARD);
            ESP_LOGI(TAG, "[Loop %lu] FORWARD: Origin -> A (%d pulses)",
                     loop_count, TEST_AB_FWD_PULSES);

            motor_control(MOTOR_FORWARD, current_speed);

            if (!test_ab_wait_pulses(TEST_AB_FWD_PULSES, 30000, &actual, &ms))
            {
                if (is_running)
                    ESP_LOGW(TAG, "[Loop %lu] FORWARD TIMEOUT: target=%d actual=%lu %lu ms%s",
                             loop_count, TEST_AB_FWD_PULSES,
                             (unsigned long)actual, (unsigned long)ms,
                             (actual == 0) ? " (霍尔无脉冲!)" : "");
                else
                    ESP_LOGW(TAG, "Interrupted during forward");
                break;
            }

            ESP_LOGI(TAG, "[Loop %lu] Reached A point: actual=%lu pulses, %lu ms",
                     loop_count, (unsigned long)actual, (unsigned long)ms);

            if (!is_running)
                break;

            vTaskDelay(pdMS_TO_TICKS(200));

            // ---------- A → 原点（后退 10 脉冲）----------
            test_ab_set_state(TEST_AB_BACKWARD);
            ESP_LOGI(TAG, "[Loop %lu] BACKWARD: A -> Origin (%d pulses)",
                     loop_count, TEST_AB_REV_PULSES);

            motor_control(MOTOR_BACKWARD, current_speed);

            if (!test_ab_wait_pulses(TEST_AB_REV_PULSES, 30000, &actual, &ms))
            {
                if (is_running)
                    ESP_LOGW(TAG, "[Loop %lu] BACKWARD TIMEOUT: target=%d actual=%lu %lu ms%s",
                             loop_count, TEST_AB_REV_PULSES,
                             (unsigned long)actual, (unsigned long)ms,
                             (actual == 0) ? " (霍尔无脉冲!)" : "");
                else
                    ESP_LOGW(TAG, "Interrupted during backward");
                break;
            }

            ESP_LOGI(TAG, "[Loop %lu] Back to Origin: actual=%lu pulses, %lu ms",
                     loop_count, (unsigned long)actual, (unsigned long)ms);

            vTaskDelay(pdMS_TO_TICKS(200));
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

/*==============================================================================
 * 霍尔往返循环测试（新增，不影响上方 TEST_AB / HALL_TRAVEL）
 *
 * 流程：前进 HALL_CYCLE_FWD_PULSES 个霍尔脉冲 → 停稳 →
 *       后退 HALL_CYCLE_REV_PULSES 个霍尔脉冲 → 停稳 → 循环
 * 起止：0x0306 data=1 启动，data=0 停止（0x0303 / 0x02FF 也会停止）
 * 每段独立 30s 超时，超时停电机并打印 TIMEOUT
 *============================================================================*/
#undef TAG
#define TAG "HALL_CYCLE"

#define HALL_CYCLE_SPEED       SPEED_LOW
#define HALL_CYCLE_POLL_MS     10
#define HALL_CYCLE_TIMEOUT_MS  30000
#define HALL_CYCLE_SETTLE_MS   300

static volatile bool s_hc_running = false;
static volatile uint32_t s_hc_loops = 0;
static TaskHandle_t s_hc_task = NULL;

/**
 * @brief 按霍尔脉冲数走一段
 * @return true=达到目标脉冲；false=被停止或超时（电机已停）
 */
static bool hall_cycle_move(bool forward, uint32_t target,
                            uint32_t *out_actual, uint32_t *out_ms)
{
    int32_t start_count = sensor_get_count();
    TickType_t t0 = xTaskGetTickCount();
    int32_t moved = 0;
    uint32_t elapsed_ms = 0;

    motor_control(forward ? MOTOR_FORWARD : MOTOR_BACKWARD, HALL_CYCLE_SPEED);

    while (1)
    {
        if (!s_hc_running)
        {
            motor_stop();
            *out_actual = (uint32_t)((moved < 0) ? -moved : moved);
            *out_ms = (uint32_t)(xTaskGetTickCount() - t0) * portTICK_PERIOD_MS;
            return false;
        }

        vTaskDelay(pdMS_TO_TICKS(HALL_CYCLE_POLL_MS));

        moved = sensor_get_count() - start_count;
        if (moved < 0)
            moved = -moved;
        elapsed_ms = (uint32_t)(xTaskGetTickCount() - t0) * portTICK_PERIOD_MS;

        if ((uint32_t)moved >= target)
        {
            motor_stop();
            *out_actual = (uint32_t)moved;
            *out_ms = elapsed_ms;
            return true;
        }

        if (elapsed_ms >= HALL_CYCLE_TIMEOUT_MS)
        {
            motor_stop();
            *out_actual = (uint32_t)moved;
            *out_ms = elapsed_ms;
            return false;
        }
    }
}

static void hall_cycle_task(void *arg)
{
    (void)arg;

    while (1)
    {
        if (!s_hc_running)
        {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }

        s_hc_loops = 0;
        ESP_LOGI(TAG, ">>> HALL_CYCLE running: FWD %d -> REV %d pulses @ speed %d <<<",
                 HALL_CYCLE_FWD_PULSES, HALL_CYCLE_REV_PULSES, HALL_CYCLE_SPEED);

        while (s_hc_running)
        {
            s_hc_loops++;
            uint32_t actual = 0;
            uint32_t ms = 0;

            /* ---- 前进段 ---- */
            ESP_LOGI(TAG, "[Loop %lu] FWD target=%d",
                     (unsigned long)s_hc_loops, HALL_CYCLE_FWD_PULSES);
            if (!hall_cycle_move(true, HALL_CYCLE_FWD_PULSES, &actual, &ms))
            {
                if (!s_hc_running)
                {
                    ESP_LOGW(TAG, "[Loop %lu] stopped during FWD (actual=%lu)",
                             (unsigned long)s_hc_loops, (unsigned long)actual);
                }
                else
                {
                    ESP_LOGW(TAG, "[Loop %lu] FWD TIMEOUT: target=%d actual=%lu %lu ms%s",
                             (unsigned long)s_hc_loops, HALL_CYCLE_FWD_PULSES,
                             (unsigned long)actual, (unsigned long)ms,
                             (actual == 0) ? " (霍尔无脉冲!)" : "");
                }
                break;
            }
            ESP_LOGI(TAG, "[Loop %lu] FWD DONE: target=%d actual=%lu %lu ms",
                     (unsigned long)s_hc_loops, HALL_CYCLE_FWD_PULSES,
                     (unsigned long)actual, (unsigned long)ms);

            vTaskDelay(pdMS_TO_TICKS(HALL_CYCLE_SETTLE_MS));
            if (!s_hc_running)
                break;

            /* ---- 后退段 ---- */
            ESP_LOGI(TAG, "[Loop %lu] REV target=%d",
                     (unsigned long)s_hc_loops, HALL_CYCLE_REV_PULSES);
            if (!hall_cycle_move(false, HALL_CYCLE_REV_PULSES, &actual, &ms))
            {
                if (!s_hc_running)
                {
                    ESP_LOGW(TAG, "[Loop %lu] stopped during REV (actual=%lu)",
                             (unsigned long)s_hc_loops, (unsigned long)actual);
                }
                else
                {
                    ESP_LOGW(TAG, "[Loop %lu] REV TIMEOUT: target=%d actual=%lu %lu ms%s",
                             (unsigned long)s_hc_loops, HALL_CYCLE_REV_PULSES,
                             (unsigned long)actual, (unsigned long)ms,
                             (actual == 0) ? " (霍尔无脉冲!)" : "");
                }
                break;
            }
            ESP_LOGI(TAG, "[Loop %lu] REV DONE: target=%d actual=%lu %lu ms",
                     (unsigned long)s_hc_loops, HALL_CYCLE_REV_PULSES,
                     (unsigned long)actual, (unsigned long)ms);

            vTaskDelay(pdMS_TO_TICKS(HALL_CYCLE_SETTLE_MS));
        }

        motor_stop();
        ESP_LOGI(TAG, ">>> HALL_CYCLE stopped, loops=%lu <<<", (unsigned long)s_hc_loops);
    }
}

int test_hall_cycle_start(void)
{
    if (s_hc_running)
    {
        ESP_LOGW(TAG, "busy, stop it first");
        return -1;
    }

    s_hc_running = true;

    if (s_hc_task == NULL)
    {
        if (xTaskCreate(hall_cycle_task, "hall_cycle", 3072, NULL, 3, &s_hc_task) != pdPASS)
        {
            ESP_LOGE(TAG, "create task failed");
            s_hc_running = false;
            return -1;
        }
    }
    else
    {
        xTaskNotifyGive(s_hc_task);
    }

    ESP_LOGI(TAG, "start: FWD %d -> REV %d pulses, loop until stop",
             HALL_CYCLE_FWD_PULSES, HALL_CYCLE_REV_PULSES);
    return 0;
}

void test_hall_cycle_stop(void)
{
    if (s_hc_running)
    {
        s_hc_running = false;
        motor_stop();
        ESP_LOGW(TAG, "stopped by command");
    }
}

bool test_hall_cycle_is_running(void)
{
    return s_hc_running;
}
