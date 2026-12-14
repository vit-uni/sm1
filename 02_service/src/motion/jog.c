/**
 * @file jog.c
 * @brief 距离点动实现：用 axis_ef 的开环虚拟位置积分判断到位
 *
 * 注意：本板霍尔当前无信号（count 恒 0、HA/HB/HC 恒 1），
 * 所以这里不再依赖霍尔，改用 axis_ef 的虚拟位置（PWM×时间积分）。
 * 换算常数 JOG_COUNTS_PER_CM 需实测标定，见下方注释。
 */
#include "jog.h"
#include "common.h"
#include "axis_ef.h"
#include "bsp_motor.h"
#include "service_motor_boost.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#undef TAG
#define TAG "JOG"

#define JOG_POLL_MS    20
#define JOG_TIMEOUT_MS 10000 /* 兜底保护：超过 10s 强制停 */
#define JOG_DWELL_MS   300
#define JOG_SPEED      SPEED_MID

/* 1cm 对应的虚拟计数（axis_ef 的 pos 单位）。
 * 标定方法：让点动走 10cm，量实际距离 D，则
 *   JOG_COUNTS_PER_CM = 10 * 当前值 / D
 * 或用 EF 示教两点：counts_per_cm = |pos_E - pos_F| / 实际距离(cm) */
#define JOG_COUNTS_PER_CM 700

static const uint8_t s_cm[JOG_DIST_NUM] = {10, 15, 20, 30};

/* 默认档位：上电固定 10cm，掉电不保存 */
static volatile uint8_t s_default_dist = 0;

typedef enum
{
    JOG_IDLE = 0,
    JOG_MOVE,
    JOG_DWELL,
} jog_state_t;

static volatile jog_state_t s_state = JOG_IDLE;
static volatile bool s_forward = true;
static volatile bool s_round_trip = false;
static volatile int32_t s_target = 0;
static volatile int32_t s_start_pos = 0;
static volatile TickType_t s_tick = 0;
static TaskHandle_t s_task = NULL;

static void jog_begin_move(bool forward)
{
    s_forward = forward;
    s_start_pos = axis_ef_get_pos();
    s_tick = xTaskGetTickCount();

    motor_boost_set_direction(forward);
    motor_boost_set_target_pwm(JOG_SPEED);
    motor_boost_start();
}

static void jog_task(void *arg)
{
    (void)arg;

    while (1)
    {
        if (s_state == JOG_IDLE)
        {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }

        if (s_state == JOG_MOVE)
        {
            int32_t moved = axis_ef_get_pos() - s_start_pos;
            if (moved < 0)
                moved = -moved;

            bool done = (moved >= s_target);
            bool timeout = ((xTaskGetTickCount() - s_tick) > pdMS_TO_TICKS(JOG_TIMEOUT_MS));

            if (done || timeout)
            {
                motor_boost_stop();
                motor_stop();

                ESP_LOGI(TAG, "%s %s: moved=%ld counts (target=%ld)%s",
                         s_forward ? "FWD" : "REV", done ? "done" : "TIMEOUT",
                         (long)moved, (long)s_target,
                         done ? "" : " (电机没转?)");

                if (done && s_round_trip)
                {
                    /* 持续往返：停 300ms 后反向，一直循环到 jog_stop() */
                    s_state = JOG_DWELL;
                    s_tick = xTaskGetTickCount();
                }
                else
                {
                    s_state = JOG_IDLE;
                }
            }
        }
        else if (s_state == JOG_DWELL)
        {
            if ((xTaskGetTickCount() - s_tick) * portTICK_PERIOD_MS >= JOG_DWELL_MS)
            {
                jog_begin_move(!s_forward);
                s_state = JOG_MOVE;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(JOG_POLL_MS));
    }
}

static int jog_start(bool forward, uint8_t dist_code, bool round_trip)
{
    if (dist_code >= JOG_DIST_NUM)
    {
        ESP_LOGW(TAG, "rejected: bad dist code %u (only 0~3)", dist_code);
        return -1;
    }

    int32_t counts = (int32_t)s_cm[dist_code] * JOG_COUNTS_PER_CM;
    if (counts <= 0)
        counts = 1;

    s_target = counts;
    s_round_trip = round_trip;
    jog_begin_move(forward);
    s_state = JOG_MOVE;

    if (s_task == NULL)
        xTaskCreate(jog_task, "jog", 2560, NULL, 3, &s_task);
    else
        xTaskNotifyGive(s_task);

    ESP_LOGI(TAG, "%s %u cm -> %ld counts (%d counts/cm)",
             round_trip ? "round-trip" : (forward ? "FWD" : "REV"),
             s_cm[dist_code], (long)counts, JOG_COUNTS_PER_CM);
    return 0;
}

int jog_move_distance(bool forward, uint8_t dist_code)
{
    return jog_start(forward, dist_code, false);
}

int jog_set_default_dist(uint8_t dist_code)
{
    if (dist_code >= JOG_DIST_NUM)
    {
        ESP_LOGW(TAG, "set dist rejected: %u (only 0~3)", dist_code);
        return -1;
    }

    s_default_dist = dist_code;
    ESP_LOGI(TAG, "default dist = %u cm (code %u)", s_cm[dist_code], dist_code);
    return 0;
}

uint8_t jog_get_default_dist(void)
{
    return s_default_dist;
}

uint8_t jog_get_default_cm(void)
{
    return s_cm[s_default_dist];
}

int jog_round_trip(uint8_t dist_code)
{
    return jog_start(true, dist_code, true);
}

void jog_stop(void)
{
    if (s_state != JOG_IDLE)
    {
        s_state = JOG_IDLE;
        s_round_trip = false;
        motor_boost_stop();
        motor_stop();
        ESP_LOGW(TAG, "stopped by user");
    }
}

bool jog_is_active(void)
{
    return s_state != JOG_IDLE;
}
