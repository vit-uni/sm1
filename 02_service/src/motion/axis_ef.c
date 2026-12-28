/**
 * @file axis_ef.c
 * @brief 按摩轴运动实现（同一份位置积分/任务）：
 *        1) 「用户自设定行程」示教与往返（多条 E/F 行程）
 *        2) 「记忆区间」Memory Zone（标记起终点 → 确认保存 → 自动往复）
 *
 * 位置模型：
 *      pos += PWM × Δt / POS_DIV      前进为正、后退为负
 *   POS_DIV=100 时满速(900) 1 秒 ≈ 9000 单位。
 *
 * 存储：
 *   NVS 命名空间 "axisef"
 *     "pos"    i32    最近一次停转位置（重启后恢复基准）
 *     "routes2" blob  全部 E/F 行程数组（固定布局，便于整体读写）
 *   NVS 命名空间 "memzone"
 *     "cfg"    blob   记忆区间 { magic, start_pos, end_pos, flags, speed_level }
 */

#include "axis_ef.h"
#include "bsp_motor.h"
#include "bsp_ir_safety.h"
#include "bsp_bat_adc.h"
#include "bsp_bat_hw.h"
#include "service_bat_mgr.h"
#include "service_motion_mode.h"
#include "service_motor_boost.h"
#include "jog.h"
#include "middleware_gatt_svc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <stdlib.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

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

/* 记忆区间（实现在文件末尾；与 E/F 行程共用位置积分和任务） */
static void mz_init(void);
static void mz_task_tick(void);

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

        /* 记忆区间：保护检测 + 往复状态机（与 E/F 行程互斥，同一拍调度） */
        mz_task_tick();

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
    mz_init(); /* 记忆区间：建互斥锁并从 NVS 读回区间 */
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

    /* 若记忆区间正在往复：先停掉（区间保留），避免两边抢 PWM */
    axis_ef_zone_stop();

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

/*==============================================================================
 * 记忆区间（Memory Zone）
 *
 * 与 E/F 用户行程共用：位置积分 pos_get()/pos_update()、20ms 任务、
 * 保护检测（电池电压/过流）、motor_control 驱动。
 * 区间与速度档位存 NVS "memzone"/"cfg"；点动由现有点动功能负责。
 *============================================================================*/
#define MZ_NVS_NS             "memzone"
#define MZ_NVS_KEY            "cfg"
#define MZ_CFG_MAGIC          0x4D5A3031u /* "MZ01" */
#define MZ_CFG_FLAG_VALID     (1u << 0)

#define MZ_TICK_MS            20   /* 控制周期，与位置积分周期一致 */
#define MZ_REVERSE_DWELL_MS   150  /* 到达边界的停顿，柔和换向 */
#define MZ_PROTECT_TICKS      10   /* 运行中每 10 拍(200ms) 采样一次保护 */
#define MZ_PROTECT_IDLE_TICKS 25   /* 空闲时 500ms 采样一次即可 */
#define MZ_MIN_TRAVEL         AXIS_EF_ZONE_MIN_TRAVEL

typedef struct
{
    uint32_t magic;
    int32_t start_pos;
    int32_t end_pos;
    uint8_t flags;       /* bit0 = 有效区间 */
    uint8_t speed_level; /* 0=低 1=中 2=高 */
    uint8_t rsv[2];
} mz_cfg_t;

typedef enum
{
    MZ_PHASE_IDLE = 0,
    MZ_PHASE_MOVE,  /* 向目标边界移动 */
    MZ_PHASE_DWELL, /* 边界停顿后反向 */
} mz_phase_t;

static SemaphoreHandle_t s_mz_mtx = NULL;

static mz_cfg_t s_mz_cfg; /* 持久化配置（已保存区间 + 速度档位） */
static volatile bool s_mz_has_zone = false;

static volatile axis_ef_zone_state_t s_mz_state = AXIS_EF_ZONE_IDLE;

/* 设定中待保存的点 */
static volatile bool s_mz_start_marked = false;
static volatile bool s_mz_end_marked = false;
static int32_t s_mz_pending_start = 0;
static int32_t s_mz_pending_end = 0;

/* 往复运行状态 */
static mz_phase_t s_mz_phase = MZ_PHASE_IDLE;
static bool s_mz_target_is_end = true;
static TickType_t s_mz_dwell_tick = 0;
static uint8_t s_mz_ramp_idx = 0;
static const uint8_t s_mz_ramp_pct[] = {60, 85, 100}; /* 起步软加速 */

static volatile bool s_mz_protect = false;
static uint8_t s_mz_protect_div = 0;

/* ---- 工具 ---- */
static void mz_lock(void)
{
    if (s_mz_mtx)
        xSemaphoreTake(s_mz_mtx, portMAX_DELAY);
}

static void mz_unlock(void)
{
    if (s_mz_mtx)
        xSemaphoreGive(s_mz_mtx);
}

static uint16_t mz_level_to_pwm(uint8_t level)
{
    switch (level)
    {
    case 1:
        return SPEED_MID;
    case 2:
        return SPEED_HIGH;
    case 0:
    default:
        return SPEED_LOW;
    }
}

/* 非阻塞停电机（不调用 motor_stop()，避免其中的 100ms 延时） */
static void mz_motor_stop_locked(void)
{
    motor_control((motor_direction_t)motor_current_dir, 0);
}

static void mz_notify(const char *msg)
{
    if (current_conn_handle == BLE_HS_CONN_HANDLE_NONE)
        return;
    send_motion_status(current_conn_handle, msg);
}

/* ---- NVS ---- */
static void mz_nvs_save_locked(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(MZ_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "zone nvs_open(rw) failed: %d", err);
        return;
    }
    nvs_set_blob(h, MZ_NVS_KEY, &s_mz_cfg, sizeof(s_mz_cfg));
    nvs_commit(h);
    nvs_close(h);
}

static void mz_nvs_load(void)
{
    memset(&s_mz_cfg, 0, sizeof(s_mz_cfg));
    s_mz_cfg.magic = MZ_CFG_MAGIC;
    s_mz_cfg.speed_level = 0;
    s_mz_has_zone = false;

    nvs_handle_t h;
    if (nvs_open(MZ_NVS_NS, NVS_READONLY, &h) != ESP_OK)
    {
        ESP_LOGI(TAG, "zone: no saved memory zone, using defaults");
        return;
    }

    mz_cfg_t tmp;
    size_t len = sizeof(tmp);
    if (nvs_get_blob(h, MZ_NVS_KEY, &tmp, &len) == ESP_OK &&
        len == sizeof(tmp) && tmp.magic == MZ_CFG_MAGIC)
    {
        s_mz_cfg = tmp;
        if (s_mz_cfg.speed_level > 2)
            s_mz_cfg.speed_level = 0;
        s_mz_has_zone = ((s_mz_cfg.flags & MZ_CFG_FLAG_VALID) != 0) &&
                        (labs((long)(s_mz_cfg.end_pos - s_mz_cfg.start_pos)) >= MZ_MIN_TRAVEL);
        if (s_mz_has_zone)
        {
            ESP_LOGI(TAG, "zone loaded: start=%ld end=%ld (len=%ld) speed_level=%u",
                     (long)s_mz_cfg.start_pos, (long)s_mz_cfg.end_pos,
                     (long)labs((long)(s_mz_cfg.end_pos - s_mz_cfg.start_pos)),
                     s_mz_cfg.speed_level);
        }
        else
        {
            ESP_LOGW(TAG, "zone: saved zone invalid/too short, ignored");
        }
    }
    nvs_close(h);
}

/* ---- 保护检测（电池电压 / 过流） ---- */
static bool mz_bat_state_protect(bat_state_t st)
{
    switch (st)
    {
    case BAT_ST_PROTECT_OV:
    case BAT_ST_PROTECT_UV:
    case BAT_ST_PROTECT_OC:
    case BAT_ST_PROTECT_TEMP:
    case BAT_ST_FAULT_LATCH:
    case BAT_ST_CRITICAL:
        return true;
    default:
        return false;
    }
}

/* 直接 ADC 兜底（bat_mgr 任务未运行时也能保护）：
 * 仅在检测到有效电池电压时才判欠压，避免 USB 供电调试时误报 */
static bool mz_adc_protect(void)
{
    float v = bat_adc_get_voltage();
    float i_a = bat_adc_get_current_a();

    if (i_a * 1000.0f > OVER_CURRENT_MA)
        return true;
    if (v > 1.0f && (v < VBAT_UV_LIMIT || v > VBAT_OV_LIMIT))
        return true;
    return false;
}

static void mz_protect_update(void)
{
    bool p = mz_bat_state_protect(bat_mgr_get_state());
    if (!p)
        p = mz_adc_protect();
    s_mz_protect = p;
}

/* ---- 往复运行 ---- */
static void mz_begin_run_locked(void)
{
    int32_t p = pos_get();
    bool go_end = labs((long)(p - s_mz_cfg.end_pos)) <= labs((long)(p - s_mz_cfg.start_pos));

    s_mz_target_is_end = go_end;
    s_mz_phase = MZ_PHASE_MOVE;
    s_mz_ramp_idx = 0;

    ESP_LOGI(TAG, "zone run: pos=%ld start=%ld end=%ld level=%u -> first %s",
             (long)p, (long)s_mz_cfg.start_pos, (long)s_mz_cfg.end_pos,
             s_mz_cfg.speed_level, go_end ? "END" : "START");
}

/* 停掉其它可能抢占 PWM 的模块（TEST_AB 属 06_test，由上层调用方先停） */
static void mz_preempt_other_modules(void)
{
    if (motion_mode_is_active())
        motion_mode_stop();
    if (axis_ef_is_running())
        axis_ef_stop();
    jog_stop();
    motor_boost_stop();
}

/* 记忆区间：保护检测 + 往复状态机，由 axis_ef_task 每 20ms 调用一次 */
static void mz_task_tick(void)
{
    /* ---- 保护采样（运行中 200ms 一次，空闲 500ms 一次） ---- */
    bool active = (s_mz_state == AXIS_EF_ZONE_RUNNING);
    uint8_t div_limit = active ? MZ_PROTECT_TICKS : MZ_PROTECT_IDLE_TICKS;
    if (++s_mz_protect_div >= div_limit)
    {
        s_mz_protect_div = 0;
        mz_protect_update();

        if (s_mz_protect)
        {
            bool stopped = false;
            mz_lock();
            if (s_mz_state == AXIS_EF_ZONE_RUNNING)
            {
                /* 保护优先于往复：立即停转并退出往复（区间保留） */
                s_mz_state = AXIS_EF_ZONE_IDLE;
                s_mz_phase = MZ_PHASE_IDLE;
                mz_motor_stop_locked();
                stopped = true;
            }
            mz_unlock();

            if (stopped)
            {
                ESP_LOGW(TAG, "zone protection triggered, motion stopped (zone kept), pos=%ld",
                         (long)pos_get());
                mz_notify("MZ:Protect");
            }
            return;
        }
    }

    /* ---- 往复状态机 ---- */
    if (s_mz_state != AXIS_EF_ZONE_RUNNING)
        return;

    mz_lock();

    if (s_mz_state == AXIS_EF_ZONE_RUNNING)
    {
        uint16_t sp = mz_level_to_pwm(s_mz_cfg.speed_level);
        int32_t p = pos_get();
        int32_t target = s_mz_target_is_end ? s_mz_cfg.end_pos : s_mz_cfg.start_pos;

        if (s_mz_phase == MZ_PHASE_MOVE)
        {
            int32_t delta = target - p;
            /* 容差取半个积分步长，停车点尽量贴近边界 */
            int32_t tol = (int32_t)sp * MZ_TICK_MS / 100 / 2 + 4;

            if (labs((long)delta) <= tol)
            {
                mz_motor_stop_locked();
                s_mz_phase = MZ_PHASE_DWELL;
                s_mz_dwell_tick = xTaskGetTickCount();
                ESP_LOGI(TAG, "zone boundary %s reached: pos=%ld target=%ld",
                         s_mz_target_is_end ? "END" : "START", (long)p, (long)target);
            }
            else
            {
                motor_direction_t dir = (delta > 0) ? MOTOR_FORWARD : MOTOR_BACKWARD;
                uint16_t pwm = (uint16_t)((uint32_t)sp * s_mz_ramp_pct[s_mz_ramp_idx] / 100);
                if (pwm < 1)
                    pwm = 1;
                motor_control(dir, pwm);
                if (s_mz_ramp_idx < (sizeof(s_mz_ramp_pct) / sizeof(s_mz_ramp_pct[0]) - 1))
                    s_mz_ramp_idx++;
            }
        }
        else if (s_mz_phase == MZ_PHASE_DWELL)
        {
            if ((xTaskGetTickCount() - s_mz_dwell_tick) * portTICK_PERIOD_MS >= MZ_REVERSE_DWELL_MS)
            {
                s_mz_target_is_end = !s_mz_target_is_end;
                s_mz_phase = MZ_PHASE_MOVE;
                s_mz_ramp_idx = 0;
                ESP_LOGI(TAG, "zone reverse -> %s", s_mz_target_is_end ? "END" : "START");
            }
        }
    }

    mz_unlock();
}

static void mz_init(void)
{
    s_mz_mtx = xSemaphoreCreateMutex();
    if (s_mz_mtx == NULL)
    {
        ESP_LOGE(TAG, "zone mutex create failed");
        return;
    }

    mz_nvs_load();

    s_mz_state = AXIS_EF_ZONE_IDLE;
    s_mz_phase = MZ_PHASE_IDLE;
    s_mz_protect = false;
}

/* 进入设定状态并清空本次待保存点（调用前需已持锁） */
static void mz_enter_setting_locked(void)
{
    s_mz_state = AXIS_EF_ZONE_SETTING;
    s_mz_phase = MZ_PHASE_IDLE;
    s_mz_start_marked = false;
    s_mz_end_marked = false;
    s_mz_pending_start = 0;
    s_mz_pending_end = 0;
}

/* 标记起点/终点（is_end=false 起点 / true 终点）：未在设定状态时自动进入设定
 * （并清空旧待保存点）。标记属高位指令：会先停掉当前正在驱动电机的运动
 * （含点动/往复），等位置积分稳定后取当前位置。 */
static int mz_mark(bool is_end)
{
    if (!s_inited || s_mz_mtx == NULL)
        return AXIS_EF_ZONE_ERR_STATE;

    /* 先停掉本模块的往复（若有） */
    mz_lock();
    bool owned = (s_mz_state == AXIS_EF_ZONE_RUNNING);
    if (owned)
    {
        s_mz_state = AXIS_EF_ZONE_IDLE;
        s_mz_phase = MZ_PHASE_IDLE;
        mz_motor_stop_locked();
    }
    mz_unlock();

    /* 再停掉其它模块（点动走 motor_boost/jog，一并停掉） */
    mz_preempt_other_modules();
    vTaskDelay(pdMS_TO_TICKS(30)); /* 等积分任务吃进最后一段位移 */

    mz_lock();
    if (s_mz_state != AXIS_EF_ZONE_SETTING)
        mz_enter_setting_locked();

    int32_t p = pos_get();
    if (!is_end)
    {
        s_mz_pending_start = p;
        s_mz_start_marked = true;
    }
    else
    {
        s_mz_pending_end = p;
        s_mz_end_marked = true;
    }
    mz_unlock();

    ESP_LOGI(TAG, "zone %s marked at pos=%ld", is_end ? "end" : "start", (long)p);
    mz_notify(is_end ? "MZ:EndMarked" : "MZ:StartMarked");
    return AXIS_EF_ZONE_OK;
}

int axis_ef_zone_mark_start(void)
{
    return mz_mark(false);
}

int axis_ef_zone_mark_end(void)
{
    return mz_mark(true);
}

int axis_ef_zone_confirm(void)
{
    if (!s_inited || s_mz_mtx == NULL)
        return AXIS_EF_ZONE_ERR_STATE;

    mz_protect_update();

    /* 确认后会开始往复：先停掉其它可能抢占 PWM 的模块（含点动） */
    mz_preempt_other_modules();

    mz_lock();
    if (s_mz_state != AXIS_EF_ZONE_SETTING)
    {
        /* 未标记过（没自动进入设定）：按"起终点未标记完"返回 */
        mz_unlock();
        ESP_LOGW(TAG, "zone confirm rejected: no marks (not in setting mode)");
        mz_notify("MZ:NotMarked");
        return AXIS_EF_ZONE_ERR_NOT_MARKED;
    }
    if (!s_mz_start_marked || !s_mz_end_marked)
    {
        mz_unlock();
        ESP_LOGW(TAG, "zone confirm rejected: start/end not both marked");
        mz_notify("MZ:NotMarked");
        return AXIS_EF_ZONE_ERR_NOT_MARKED;
    }

    int32_t len = labs((long)(s_mz_pending_end - s_mz_pending_start));
    if (len < MZ_MIN_TRAVEL)
    {
        mz_unlock();
        ESP_LOGW(TAG, "zone confirm rejected: too short (%ld < %d) (区间过短)",
                 (long)len, MZ_MIN_TRAVEL);
        mz_notify("MZ:TooShort");
        return AXIS_EF_ZONE_ERR_TOO_SHORT;
    }

    if (s_mz_protect)
    {
        mz_unlock();
        ESP_LOGW(TAG, "zone confirm rejected: protection active");
        mz_notify("MZ:Protect");
        return AXIS_EF_ZONE_ERR_PROTECT;
    }

    /* 保存区间（覆盖旧区间），同时丢弃待保存标记 */
    s_mz_cfg.magic = MZ_CFG_MAGIC;
    s_mz_cfg.start_pos = s_mz_pending_start;
    s_mz_cfg.end_pos = s_mz_pending_end;
    s_mz_cfg.flags = MZ_CFG_FLAG_VALID;
    s_mz_has_zone = true;
    s_mz_start_marked = false;
    s_mz_end_marked = false;
    mz_nvs_save_locked();

    /* 切换到自动往复模式 */
    mz_motor_stop_locked();
    s_mz_state = AXIS_EF_ZONE_RUNNING;
    mz_begin_run_locked();
    mz_unlock();

    ESP_LOGI(TAG, "zone saved: start=%ld end=%ld len=%ld level=%u, auto reciprocate started",
             (long)s_mz_cfg.start_pos, (long)s_mz_cfg.end_pos, (long)len, s_mz_cfg.speed_level);
    mz_notify("MZ:Saved");
    return AXIS_EF_ZONE_OK;
}

/* 丢弃本次标记（不保存），保留旧区间；随时可调 */
int axis_ef_zone_cancel(void)
{
    if (!s_inited || s_mz_mtx == NULL)
        return AXIS_EF_ZONE_ERR_STATE;

    mz_lock();
    bool owned = (s_mz_state == AXIS_EF_ZONE_RUNNING);
    if (owned)
        mz_motor_stop_locked();

    s_mz_state = AXIS_EF_ZONE_IDLE;
    s_mz_phase = MZ_PHASE_IDLE;
    s_mz_start_marked = false;
    s_mz_end_marked = false;
    s_mz_pending_start = 0;
    s_mz_pending_end = 0;
    mz_unlock();

    ESP_LOGI(TAG, "zone setting cancelled (unsaved), old zone %s",
             s_mz_has_zone ? "kept" : "none");
    mz_notify("MZ:Unsaved");
    return AXIS_EF_ZONE_OK;
}

int axis_ef_zone_start(void)
{
    if (!s_inited || s_mz_mtx == NULL)
        return AXIS_EF_ZONE_ERR_STATE;

    mz_protect_update();

    mz_lock();
    if (!s_mz_has_zone)
    {
        mz_unlock();
        ESP_LOGW(TAG, "zone start rejected: no saved zone");
        return AXIS_EF_ZONE_ERR_NO_ZONE;
    }
    if (s_mz_protect)
    {
        mz_unlock();
        ESP_LOGW(TAG, "zone start rejected: protection active");
        mz_notify("MZ:Protect");
        return AXIS_EF_ZONE_ERR_PROTECT;
    }
    mz_unlock();

    mz_preempt_other_modules();

    mz_lock();
    if (!s_mz_has_zone)
    {
        mz_unlock();
        return AXIS_EF_ZONE_ERR_NO_ZONE;
    }
    /* 未确认的待保存点直接丢弃，按已保存区间启动 */
    s_mz_start_marked = false;
    s_mz_end_marked = false;
    s_mz_pending_start = 0;
    s_mz_pending_end = 0;
    s_mz_state = AXIS_EF_ZONE_RUNNING;
    mz_begin_run_locked();
    mz_unlock();

    mz_notify("MZ:Run");
    return AXIS_EF_ZONE_OK;
}

void axis_ef_zone_stop(void)
{
    if (!s_inited || s_mz_mtx == NULL)
        return;

    bool owned = false;

    mz_lock();
    if (s_mz_state == AXIS_EF_ZONE_RUNNING)
    {
        /* 只退出往复，区间保留 */
        s_mz_state = AXIS_EF_ZONE_IDLE;
        s_mz_phase = MZ_PHASE_IDLE;
        owned = true;
        mz_motor_stop_locked();
    }
    mz_unlock();

    if (owned)
    {
        ESP_LOGI(TAG, "zone stopped, pos=%ld", (long)pos_get());
        mz_notify("MZ:Stop");
    }
}

int axis_ef_zone_clear(void)
{
    if (!s_inited || s_mz_mtx == NULL)
        return AXIS_EF_ZONE_ERR_STATE;

    mz_lock();
    bool owned = (s_mz_state == AXIS_EF_ZONE_RUNNING);
    if (owned)
        mz_motor_stop_locked();

    s_mz_state = AXIS_EF_ZONE_IDLE;
    s_mz_phase = MZ_PHASE_IDLE;
    s_mz_start_marked = false;
    s_mz_end_marked = false;
    s_mz_pending_start = 0;
    s_mz_pending_end = 0;
    s_mz_cfg.magic = MZ_CFG_MAGIC;
    s_mz_cfg.start_pos = 0;
    s_mz_cfg.end_pos = 0;
    s_mz_cfg.flags = 0;
    s_mz_has_zone = false;
    mz_nvs_save_locked();
    mz_unlock();

    ESP_LOGI(TAG, "zone cleared");
    return AXIS_EF_ZONE_OK;
}

int axis_ef_zone_set_speed_level(uint8_t level)
{
    if (!s_inited || s_mz_mtx == NULL)
        return AXIS_EF_ZONE_ERR_STATE;
    if (level > 2)
        return AXIS_EF_ZONE_ERR_PARAM;

    mz_lock();
    s_mz_cfg.speed_level = level;
    mz_nvs_save_locked();
    mz_unlock();

    ESP_LOGI(TAG, "zone speed level=%u -> pwm=%u", level, mz_level_to_pwm(level));
    return AXIS_EF_ZONE_OK;
}

bool axis_ef_zone_is_setting(void)
{
    return s_mz_state == AXIS_EF_ZONE_SETTING;
}

bool axis_ef_zone_is_running(void)
{
    return s_mz_state == AXIS_EF_ZONE_RUNNING;
}

bool axis_ef_zone_has_zone(void)
{
    return s_mz_has_zone;
}
