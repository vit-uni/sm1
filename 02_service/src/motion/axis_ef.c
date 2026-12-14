/**
 * @file axis_ef.c
 * @brief 按摩轴「用户自设定行程」示教与往返（多条）实现
 *
 * 位置模型：
 *      pos += PWM × Δt / POS_DIV      前进为正、后退为负
 *   POS_DIV=100 时满速(900) 1 秒 ≈ 9000 单位。
 *
 * 存储：
 *   NVS 命名空间 "axisef"
 *     "pos"    i32    最近一次停转位置（重启后恢复基准）
 *     "routes" blob   全部行程数组（固定布局，便于整体读写）
 */

#include "axis_ef.h"
#include "bsp_motor.h"
#include "bsp_ir_safety.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <stdlib.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#undef TAG
#define TAG "AXIS_EF"

/*==============================================================================
 * 常量
 *============================================================================*/
#define EF_TICK_MS 20
#define EF_DWELL_MS 300
#define EF_POS_DIV 100
#define EF_MIN_TRAVEL 2000 /* E、F 最小行程（约 0.22s @900） */
#define EF_MAX_DT_US 2000000
#define EF_POS_SAVE_MS 10000

#define EF_NVS_NS "axisef"
#define EF_NVS_KEY_POS "pos"
#define EF_NVS_KEY_ROUTES "routes2" /* 布局变更后换 key，旧数据自动作废 */
/* 速度不做持久化：每次 START 都从低速起步，见 axis_ef_start() */

/* flags 位 */
#define EF_FLAG_E_TAUGHT (1u << 0)
#define EF_FLAG_F_TAUGHT (1u << 1)
#define EF_FLAG_RUNNING (1u << 2)

/*==============================================================================
 * 数据结构
 *============================================================================*/

/* 固定布局，直接以 blob 存 NVS（16 字节/条）
 * 注意：速度不在这里，速度是全局一份，见 s_speed_ef/s_speed_fe */
typedef struct
{
    int32_t pos_e;  /* E 点位置 */
    int32_t pos_f;  /* F 点位置 */
    uint8_t flags;  /* bit0=E已示教 bit1=F已示教 */
    uint8_t rsv[7]; /* 对齐预留，保证 16 字节 */
} ef_route_t;

typedef enum
{
    EF_ST_IDLE = 0,
    EF_ST_MOVE,
    EF_ST_DWELL,
} ef_state_t;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static int32_t s_pos = 0;
static int64_t s_last_us = 0;

static ef_route_t s_routes[AXIS_EF_MAX_ROUTES];

/* 全局往返速度：所有行程共用，运行中可随时改
 * 不做持久化；每次停车后复位为 SPEED_LOW，保证下次不设速时以低速起步 */
static volatile uint16_t s_speed_ef = SPEED_LOW; /* E→F */
static volatile uint16_t s_speed_fe = SPEED_LOW; /* F→E */

static volatile bool s_running = false;
static volatile ef_state_t s_state = EF_ST_IDLE;
static volatile uint8_t s_active = 0; /* 正在运行的行程编号 1..N，0=无 */
static volatile bool s_target_is_f = true;
static TickType_t s_dwell_tick = 0;
static TickType_t s_last_save_tick = 0;

static bool s_inited = false;

/*==============================================================================
 * 工具
 *============================================================================*/
static bool idx_valid(uint8_t idx)
{
    return (idx >= 1 && idx <= AXIS_EF_MAX_ROUTES);
}

static ef_route_t *route_of(uint8_t idx)
{
    return idx_valid(idx) ? &s_routes[idx - 1] : NULL;
}

static bool is_valid_speed(uint16_t s)
{
    return (s == SPEED_LOW || s == SPEED_MID || s == SPEED_HIGH);
}

/*==============================================================================
 * 位置积分
 *============================================================================*/
static void pos_update(void)
{
    int64_t now = esp_timer_get_time();
    int64_t dt_us;

    portENTER_CRITICAL(&s_lock);
    dt_us = now - s_last_us;
    s_last_us = now;
    portEXIT_CRITICAL(&s_lock);

    if (dt_us <= 0)
        return;
    if (dt_us > EF_MAX_DT_US)
        dt_us = EF_MAX_DT_US;

    int pwm = motor_current_speed;
    if (pwm <= 0)
        return;

    int32_t delta = (int32_t)(((int64_t)pwm * dt_us) / (1000 * EF_POS_DIV));
    if (delta == 0)
        return;
    if (motor_current_dir != MOTOR_FORWARD)
        delta = -delta;

    portENTER_CRITICAL(&s_lock);
    s_pos += delta;
    portEXIT_CRITICAL(&s_lock);
}

static int32_t pos_get(void)
{
    portENTER_CRITICAL(&s_lock);
    int32_t v = s_pos;
    portEXIT_CRITICAL(&s_lock);
    return v;
}

/*==============================================================================
 * NVS
 *============================================================================*/
static void ef_nvs_save(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(EF_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "nvs_open(rw) failed: %d", err);
        return;
    }

    nvs_set_i32(h, EF_NVS_KEY_POS, pos_get());
    nvs_set_blob(h, EF_NVS_KEY_ROUTES, s_routes, sizeof(s_routes));
    nvs_commit(h);
    nvs_close(h);
}

static void ef_nvs_load(void)
{
    /* 默认值：全部未示教、低速 */
    memset(s_routes, 0, sizeof(s_routes));
    s_speed_ef = SPEED_LOW;
    s_speed_fe = SPEED_LOW;

    nvs_handle_t h;
    esp_err_t err = nvs_open(EF_NVS_NS, NVS_READONLY, &h);
    if (err != ESP_OK)
    {
        ESP_LOGI(TAG, "no saved EF data (%d), using defaults", err);
        return;
    }

    int32_t v32 = 0;
    if (nvs_get_i32(h, EF_NVS_KEY_POS, &v32) == ESP_OK)
        s_pos = v32;

    size_t blob_len = sizeof(s_routes);
    if (nvs_get_blob(h, EF_NVS_KEY_ROUTES, s_routes, &blob_len) != ESP_OK ||
        blob_len != sizeof(s_routes))
    {
        memset(s_routes, 0, sizeof(s_routes));
        ESP_LOGW(TAG, "routes blob missing/mismatch, reset");
    }

    nvs_close(h);

    for (int i = 0; i < AXIS_EF_MAX_ROUTES; i++)
    {
        if (s_routes[i].flags & (EF_FLAG_E_TAUGHT | EF_FLAG_F_TAUGHT))
        {
            ESP_LOGI(TAG, "route %d: E=%ld(%d) F=%ld(%d)",
                     i + 1, (long)s_routes[i].pos_e, (s_routes[i].flags & EF_FLAG_E_TAUGHT) != 0,
                     (long)s_routes[i].pos_f, (s_routes[i].flags & EF_FLAG_F_TAUGHT) != 0);
        }
    }
    ESP_LOGI(TAG, "loaded, pos=%ld speed=%u/%u", (long)s_pos, s_speed_ef, s_speed_fe);
}

/*==============================================================================
 * 往返状态机
 *============================================================================*/
static void ef_enter_move(uint8_t idx, bool target_is_f)
{
    ef_route_t *r = route_of(idx);
    if (!r)
        return;

    s_target_is_f = target_is_f;
    s_state = EF_ST_MOVE;

    uint16_t sp = target_is_f ? s_speed_ef : s_speed_fe;
    int32_t target = target_is_f ? r->pos_f : r->pos_e;
    int32_t delta = target - pos_get();
    motor_direction_t dir = (delta > 0) ? MOTOR_FORWARD : MOTOR_BACKWARD;

    motor_control(dir, sp); /* 立即起转，不等下一拍 */

    ESP_LOGI(TAG, "route %u: move -> %s (pos=%ld target=%ld sp=%u)",
             idx, target_is_f ? "F" : "E", (long)pos_get(), (long)target, (unsigned)sp);
}

static void ef_tick(void)
{
    uint8_t idx = s_active;
    ef_route_t *r = route_of(idx);

    if (!r)
    {
        s_running = false;
        s_state = EF_ST_IDLE;
        return;
    }

    switch (s_state)
    {
    case EF_ST_MOVE:
    {
        int32_t target = s_target_is_f ? r->pos_f : r->pos_e;
        uint16_t sp = s_target_is_f ? s_speed_ef : s_speed_fe; /* 每拍都读全局，改速立即生效 */
        int32_t delta = target - pos_get();

        /* 一个积分步长的容差，避免冲过头在端点来回抖 */
        int32_t tol = (int32_t)sp * EF_TICK_MS / EF_POS_DIV + 4;

        if (labs((long)delta) <= tol)
        {
            motor_stop();
            s_state = EF_ST_DWELL;
            s_dwell_tick = xTaskGetTickCount();
            ESP_LOGI(TAG, "route %u: arrived %s, dwell %dms",
                     idx, s_target_is_f ? "F" : "E", EF_DWELL_MS);
        }
        else
        {
            motor_direction_t dir = (delta > 0) ? MOTOR_FORWARD : MOTOR_BACKWARD;
            motor_control(dir, sp);
        }
        break;
    }

    case EF_ST_DWELL:
        if ((xTaskGetTickCount() - s_dwell_tick) * portTICK_PERIOD_MS >= EF_DWELL_MS)
        {
            ef_enter_move(idx, !s_target_is_f);
        }
        break;

    case EF_ST_IDLE:
    default:
        break;
    }
}

static void axis_ef_task(void *arg)
{
    ESP_LOGI(TAG, "task started");

    while (1)
    {
        pos_update();

        if (s_running)
        {
#if !IR_TEST_MODE
            if (ir_safety_is_obstacle())
            {
                ESP_LOGW(TAG, "obstacle detected, abort EF run");
                axis_ef_stop();
            }
            else
#endif
            {
                ef_tick();

                if ((xTaskGetTickCount() - s_last_save_tick) * portTICK_PERIOD_MS >= EF_POS_SAVE_MS)
                {
                    s_last_save_tick = xTaskGetTickCount();
                    ef_nvs_save();
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(EF_TICK_MS));
    }
}

/*==============================================================================
 * 生命周期
 *============================================================================*/
void axis_ef_init(void)
{
    if (s_inited)
        return;

    ef_nvs_load();
    s_last_us = esp_timer_get_time();
    s_last_save_tick = xTaskGetTickCount();
    s_inited = true;

    BaseType_t rc = xTaskCreate(axis_ef_task, "axis_ef", 3 * 1024, NULL, 3, NULL);
    if (rc != pdPASS)
        ESP_LOGE(TAG, "task create failed");
}

/*==============================================================================
 * 示教
 *============================================================================*/
int axis_ef_teach_e(uint8_t idx)
{
    ef_route_t *r = route_of(idx);
    if (!r)
        return AXIS_EF_ERR_PARAM;

    axis_ef_stop(); /* 高位指令：中断往返 */
    pos_update();

    r->pos_e = pos_get();
    r->flags |= EF_FLAG_E_TAUGHT;
    ef_nvs_save();

    ESP_LOGI(TAG, "route %u: teach E pos=%ld (F=%ld)", idx, (long)r->pos_e, (long)r->pos_f);
    return AXIS_EF_OK;
}

int axis_ef_teach_f(uint8_t idx)
{
    ef_route_t *r = route_of(idx);
    if (!r)
        return AXIS_EF_ERR_PARAM;

    axis_ef_stop();
    pos_update();

    r->pos_f = pos_get();
    r->flags |= EF_FLAG_F_TAUGHT;
    ef_nvs_save();

    ESP_LOGI(TAG, "route %u: teach F pos=%ld (E=%ld)", idx, (long)r->pos_f, (long)r->pos_e);
    return AXIS_EF_OK;
}

void axis_ef_clear(uint8_t idx)
{
    axis_ef_stop();

    if (idx == AXIS_EF_INDEX_ALL)
    {
        for (int i = 0; i < AXIS_EF_MAX_ROUTES; i++)
        {
            s_routes[i].pos_e = 0;
            s_routes[i].pos_f = 0;
            s_routes[i].flags = 0;
        }
        ESP_LOGI(TAG, "all routes cleared");
    }
    else if (idx_valid(idx))
    {
        s_routes[idx - 1].pos_e = 0;
        s_routes[idx - 1].pos_f = 0;
        s_routes[idx - 1].flags = 0;
        ESP_LOGI(TAG, "route %u cleared", idx);
    }

    ef_nvs_save();
}

/*==============================================================================
 * 往返运行
 *============================================================================*/
int axis_ef_start(uint8_t idx)
{
    ef_route_t *r = route_of(idx);
    if (!r)
        return AXIS_EF_ERR_PARAM;

    if (!(r->flags & EF_FLAG_E_TAUGHT) || !(r->flags & EF_FLAG_F_TAUGHT))
    {
        ESP_LOGW(TAG, "route %u start rejected: not taught", idx);
        return AXIS_EF_ERR_NOT_TAUGHT;
    }

    if (labs((long)(r->pos_f - r->pos_e)) < EF_MIN_TRAVEL)
    {
        ESP_LOGW(TAG, "route %u start rejected: E/F too close (%ld)",
                 idx, (long)(r->pos_f - r->pos_e));
        return AXIS_EF_ERR_TOO_CLOSE;
    }

    /* 本次 START 之前刚设的速度要保留：axis_ef_stop() 会把速度复位成低速，
     * 所以先存下来，停完再还原。没设过就还是低速，即"默认低速起步"。 */
    uint16_t sp_ef_req = s_speed_ef;
    uint16_t sp_fe_req = s_speed_fe;

    axis_ef_stop(); /* 清掉上一次的运行状态（并复位速度） */

    s_speed_ef = sp_ef_req;
    s_speed_fe = sp_fe_req;

    int32_t p = pos_get();
    bool go_f = labs((long)(p - r->pos_f)) <= labs((long)(p - r->pos_e));

    s_active = idx;
    s_running = true;
    s_last_save_tick = xTaskGetTickCount();
    ef_enter_move(idx, go_f);

    ESP_LOGI(TAG, "route %u start: E=%ld F=%ld pos=%ld -> first target %s (sp=%u)",
             idx, (long)r->pos_e, (long)r->pos_f, (long)p, go_f ? "F" : "E",
             (unsigned)s_speed_ef);
    return AXIS_EF_OK;
}

void axis_ef_stop(void)
{
    bool was_running = s_running;

    s_running = false;
    s_state = EF_ST_IDLE;

    motor_stop();

    if (was_running)
    {
        /* 本次运行结束：速度复位为低速，下次不显式设速就直接以低速起步 */
        s_speed_ef = SPEED_LOW;
        s_speed_fe = SPEED_LOW;

        pos_update();
        ef_nvs_save();
        ESP_LOGI(TAG, "route %u stopped at pos=%ld, speed reset to %u",
                 s_active, (long)pos_get(), (unsigned)SPEED_LOW);
    }
}

bool axis_ef_is_running(void) { return s_running; }

uint8_t axis_ef_get_active_index(void) { return s_active; }

/*==============================================================================
 * 速度
 *============================================================================*/
int axis_ef_set_speed(uint16_t speed_ef, uint16_t speed_fe)
{
    if (!is_valid_speed(speed_ef))
        return AXIS_EF_ERR_PARAM;

    if (speed_fe == 0)
        speed_fe = speed_ef; /* 0 = 同速 */
    if (!is_valid_speed(speed_fe))
        return AXIS_EF_ERR_PARAM;

    /* 只作用于本次运行：不写 NVS，停车后会复位为低速 */
    s_speed_ef = speed_ef;
    s_speed_fe = speed_fe;

    ESP_LOGI(TAG, "speed set: E->F=%u F->E=%u%s", speed_ef, speed_fe,
             s_running ? " (take effect immediately)" : " (reset to LOW on next start)");
    return AXIS_EF_OK;
}

int axis_ef_set_speed_level(uint8_t level)
{
    uint16_t sp;

    switch (level)
    {
    case 0:
        sp = SPEED_LOW;
        break;
    case 1:
        sp = SPEED_MID;
        break;
    case 2:
        sp = SPEED_HIGH;
        break;
    default:
        return AXIS_EF_ERR_PARAM;
    }

    return axis_ef_set_speed(sp, sp);
}

uint16_t axis_ef_get_speed_ef(void) { return s_speed_ef; }
uint16_t axis_ef_get_speed_fe(void) { return s_speed_fe; }

uint8_t axis_ef_get_speed_level(void)
{
    if (s_speed_ef == SPEED_LOW && s_speed_fe == SPEED_LOW)
        return 0;
    if (s_speed_ef == SPEED_MID && s_speed_fe == SPEED_MID)
        return 1;
    if (s_speed_ef == SPEED_HIGH && s_speed_fe == SPEED_HIGH)
        return 2;
    return 0xFF; /* 两向不同速 */
}

/*==============================================================================
 * 状态查询
 *============================================================================*/
int32_t axis_ef_get_pos(void) { return pos_get(); }

int32_t axis_ef_get_point_e(uint8_t idx)
{
    ef_route_t *r = route_of(idx);
    return r ? r->pos_e : 0;
}

int32_t axis_ef_get_point_f(uint8_t idx)
{
    ef_route_t *r = route_of(idx);
    return r ? r->pos_f : 0;
}

bool axis_ef_is_e_taught(uint8_t idx)
{
    ef_route_t *r = route_of(idx);
    return r ? ((r->flags & EF_FLAG_E_TAUGHT) != 0) : false;
}

bool axis_ef_is_f_taught(uint8_t idx)
{
    ef_route_t *r = route_of(idx);
    return r ? ((r->flags & EF_FLAG_F_TAUGHT) != 0) : false;
}

uint8_t axis_ef_get_flags(uint8_t idx)
{
    ef_route_t *r = route_of(idx);
    if (!r)
        return 0;

    uint8_t f = 0;
    if (r->flags & EF_FLAG_E_TAUGHT)
        f |= EF_FLAG_E_TAUGHT;
    if (r->flags & EF_FLAG_F_TAUGHT)
        f |= EF_FLAG_F_TAUGHT;
    if (s_running && s_active == idx)
        f |= EF_FLAG_RUNNING;
    return f;
}
