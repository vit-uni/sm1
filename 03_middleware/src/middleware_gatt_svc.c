/**
 * @file middleware_gatt_svc.c
 * @brief GATT服务实现文件
 */

#include "middleware_gatt_svc.h"
#include "common.h"
#include "esp_timer.h"
#include "service_motion_mode.h"
#include "bsp_motor.h"
#include "service_motor_boost.h"
#include "test_ab.h"
#include "axis_ef.h"
#include "jog.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>
#include <string.h>

/*==============================================================================
 * 日志标签 (覆盖 common.h 中的 TAG)
 *============================================================================*/
#undef TAG
#define TAG "GATT"

/*==============================================================================
 * BLE 限流控制变量
 *============================================================================*/
static uint32_t last_heartbeat_time = 0;
static uint32_t last_progress_time = 0;
static uint32_t last_send_time = 0;
static int heartbeat_counter = 0;

#define HEARTBEAT_INTERVAL_MS 15000
#define PROGRESS_INTERVAL_MS 10000
#define MIN_SEND_INTERVAL_MS 500
#define MAX_HEARTBEAT_COUNT 3

/*==============================================================================
 * 协议定义
 *============================================================================*/
#define FRAME_HEADER_1 0x55
#define FRAME_HEADER_2 0xAA
#define FRAME_TAIL 0x5A

#define CMD_SET_CONFIG 0x0200
#define CMD_START 0x0201
#define CMD_STOP 0x0202
#define CMD_GET_CONFIG 0x0203
#define CMD_CLEAR_CONFIG 0x0204
#define CMD_SET_SPEED 0x0205
#define CMD_JOG_SET_DIST 0x0207 /* 设置点动默认距离：0/1/2/3 = 10/15/20/30cm */

#define CMD_MOTOR_FORWARD 0x02FD
#define CMD_MOTOR_BACKWARD 0x02FE
#define CMD_MOTOR_STOP 0x02FF

#define CMD_MOTOR_TEST_LOW 0x02F0
#define CMD_MOTOR_TEST_MID 0x02F1
#define CMD_MOTOR_TEST_HIGH 0x02F2

#define CMD_TEST_CONFIG 0x0301
#define CMD_TEST_START 0x0302
#define CMD_TEST_STOP 0x0303
#define CMD_TEST_HALL_TRAVEL 0x0304 /* 霍尔行程测试：dir(1)+pulses(2)，pulses=0 停止 */
#define CMD_TEST_RUNNING_PULSE 0x0305 /* 直接启动跑步模式：step(1)+speed(2)，step=0 跑全部 9 步 */
#define CMD_TEST_HALL_CYCLE 0x0306    /* 霍尔往返循环测试：data=1 启动（前进8→后退8循环），data=0 停止 */

/* E/F 点示教与往返（0x05xx） */
#define CMD_EF_SET_SPEED 0x0500
#define CMD_EF_TEACH_E 0x0501
#define CMD_EF_TEACH_F 0x0502
#define CMD_EF_START 0x0503
#define CMD_EF_STOP 0x0504
#define CMD_EF_GET_INFO 0x0505
#define CMD_EF_CLEAR 0x0506
#define CMD_EF_GET_POINTS 0x0507

/* 记忆区间 Memory Zone（0x0512~0x0517；点动由现有点动功能负责；
 * 启动/停止复用通用指令 0x0201 START / 0x0202 STOP） */
#define CMD_MZ_MARK_START 0x0512 /* 标记起点（取当前位置） */
#define CMD_MZ_MARK_END 0x0513   /* 标记终点（取当前位置） */
#define CMD_MZ_CONFIRM 0x0514    /* 确认保存区间并切换自动往复 */
#define CMD_MZ_CANCEL 0x0515     /* 丢弃本次标记不保存（保留旧区间） */
#define CMD_MZ_SET_SPEED 0x0516  /* 设置速度档位 0/1/2 */
#define CMD_MZ_CLEAR 0x0517      /* 清除已保存区间 */
#define MODE_ID_MEMORY_ZONE 0x80 /* SET_CONFIG mode_id：选中记忆区间（START/STOP 控制） */

/*==============================================================================
 * TEST 模式状态
 *============================================================================*/
static bool test_mode_configured = false;

/*==============================================================================
 * 用户自设定行程状态
 * E/F 点行程由 0x0200 SET_CONFIG 的 mode_id(0x81~0x88) 选中，
 * 再由 0x0201 START 启动，实现"同一条开始指令启动用户自设定 N"
 *============================================================================*/
static uint8_t s_ef_selected = 0; /* 0 = 未选中用户行程 */
static bool s_mz_selected = false; /* true = 当前选中记忆区间（0x0201 启动 / 0x0202 停止） */

/*==============================================================================
 * 私有函数声明
 *============================================================================*/
static int cmd_chr_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg);
static int notify_chr_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg);
static uint8_t calc_checksum(uint8_t *data, uint16_t len);
static void send_response(uint16_t conn_handle, uint16_t cmd, uint8_t *content, uint8_t content_len);
static void send_ack(uint16_t conn_handle, uint16_t cmd);
static void motor_direct(uint16_t conn_handle, uint16_t cmd, bool forward, uint16_t speed);
static void stop_all_motion(void);
static void handle_set_config(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void handle_start(uint16_t conn_handle);
static void handle_stop(uint16_t conn_handle);
static void handle_get_config(uint16_t conn_handle);
static void handle_clear_config(uint16_t conn_handle);
static void handle_set_speed(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void parse_protocol_frame(uint16_t conn_handle, uint8_t *data, uint16_t len);

static void handle_test_config(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void handle_test_start(uint16_t conn_handle);
static void handle_test_stop(uint16_t conn_handle);

static void handle_ef_teach(uint16_t conn_handle, uint16_t cmd, bool is_e, uint8_t *data, uint8_t len);
static void handle_ef_start(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void handle_ef_stop(uint16_t conn_handle);
static void handle_ef_set_speed(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void handle_ef_get_info(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void handle_ef_get_points(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void handle_ef_clear(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void stop_other_motion(void);

static void send_mz_result(uint16_t conn_handle, uint16_t cmd, int rc);
static void preempt_all_motion_for_mz(void);
static void handle_mz_mark_start(uint16_t conn_handle);
static void handle_mz_mark_end(uint16_t conn_handle);
static void handle_mz_confirm(uint16_t conn_handle);
static void handle_mz_cancel(uint16_t conn_handle);
static void handle_mz_set_speed(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void handle_mz_clear(uint16_t conn_handle);

/*==============================================================================
 * GATT 服务定义
 *============================================================================*/
static const ble_uuid16_t custom_svc_uuid = BLE_UUID16_INIT(0xFFF0);
static const ble_uuid16_t cmd_chr_uuid = BLE_UUID16_INIT(0xFFF1);
static const ble_uuid16_t notify_chr_uuid = BLE_UUID16_INIT(0xFFF2);

static uint8_t cmd_chr_val[20];
uint16_t cmd_chr_val_handle;
uint16_t notify_chr_val_handle;
static uint16_t notify_cccd_val = 0;

static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &custom_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]){{.uuid = &cmd_chr_uuid.u,
                                                        .access_cb = cmd_chr_access,
                                                        .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
                                                        .val_handle = &cmd_chr_val_handle},
                                                       {.uuid = &notify_chr_uuid.u,
                                                        .access_cb = notify_chr_access,
                                                        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                                                        .val_handle = &notify_chr_val_handle,
                                                        .descriptors =
                                                            (struct ble_gatt_dsc_def[]){
                                                                {
                                                                    .uuid = BLE_UUID16_DECLARE(0x2902),
                                                                    .att_flags = BLE_ATT_F_READ | BLE_ATT_F_WRITE,
                                                                    .access_cb = notify_chr_access,
                                                                },
                                                                {0},
                                                            }},
                                                       {0}},
    },
    {0},
};

/*==============================================================================
 * 协议辅助函数
 *============================================================================*/

static uint8_t calc_checksum(uint8_t *data, uint16_t len)
{
    uint16_t checksum = 0;
    for (uint16_t i = 0; i < len; i++)
    {
        checksum += data[i];
    }
    return (uint8_t)(256 - (checksum % 256));
}

static void send_response(uint16_t conn_handle, uint16_t cmd, uint8_t *content, uint8_t content_len)
{
    uint8_t frame[256];
    uint16_t idx = 0;

    frame[idx++] = FRAME_HEADER_1;
    frame[idx++] = FRAME_HEADER_2;

    uint16_t len = 2 + content_len;
    frame[idx++] = len & 0xFF;
    frame[idx++] = (len >> 8) & 0xFF;

    frame[idx++] = cmd & 0xFF;
    frame[idx++] = (cmd >> 8) & 0xFF;

    if (content && content_len > 0)
    {
        memcpy(&frame[idx], content, content_len);
        idx += content_len;
    }

    uint8_t checksum = calc_checksum(frame, idx);
    frame[idx++] = checksum;
    frame[idx++] = FRAME_TAIL;

    send_notification(conn_handle, frame, idx);
}

/* 回一字节 0x01 确认 */
static void send_ack(uint16_t conn_handle, uint16_t cmd)
{
    uint8_t resp = 0x01;
    send_response(conn_handle, cmd, &resp, 1);
}

/* 直控电机（开环持续转动）并回 ACK。
 * 前进/后退属于高位指令：先停掉所有可能抢 PWM 的模块，
 * 之后一直转到收到 STOP(0x0202) / MOTOR_STOP(0x02FF)；
 * 行驶中可用 SET_SPEED(0x0205) 改速度。 */
static void motor_direct(uint16_t conn_handle, uint16_t cmd, bool forward, uint16_t speed)
{
    if (test_ab_is_running())
        test_ab_stop();
    if (test_hall_cycle_is_running())
        test_hall_cycle_stop();
    if (motion_mode_is_active())
        motion_mode_stop();
    if (axis_ef_is_running())
    {
        ESP_LOGW(TAG, "manual move preempts EF run");
        axis_ef_stop();
    }
    if (axis_ef_zone_is_running())
    {
        ESP_LOGW(TAG, "manual move preempts memory zone run");
        axis_ef_zone_stop();
    }

    jog_stop();
    motor_boost_stop();
    vTaskDelay(pdMS_TO_TICKS(50));

    motor_boost_set_direction(forward);
    motor_boost_set_target_pwm(speed);
    motor_boost_start();
    motion_mode_set_current_speed(speed);
    send_ack(conn_handle, cmd);
}

/* 设置点动默认距离：content 1 字节档位，回包 2 字节 [结果, 当前距离cm] */
static void handle_jog_set_dist(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    uint8_t code = (len >= 1) ? data[0] : 0;
    int rc = jog_set_default_dist(code);

    uint8_t resp[2];
    resp[0] = (rc == 0) ? 0x01 : 0x00;
    resp[1] = jog_get_default_cm();
    send_response(conn_handle, CMD_JOG_SET_DIST, resp, sizeof(resp));
}

/* 停掉其它运动模块（保留各自配置），用于 E/F 往返/记忆区间启动前 */
static void stop_other_motion(void)
{
    if (test_ab_is_running())
        test_ab_stop();
    if (test_hall_cycle_is_running())
        test_hall_cycle_stop();

    if (motion_mode_is_active())
        motion_mode_stop();

    axis_ef_stop();
    jog_stop();
    axis_ef_zone_stop();
    motor_boost_stop();
    vTaskDelay(pdMS_TO_TICKS(150));
}  

/* 停掉所有运动并清空旧配置 */
static void stop_all_motion(void)
{
    if (test_ab_is_running())
        test_ab_stop();
    if (test_hall_cycle_is_running())
        test_hall_cycle_stop();

    if (motion_mode_is_active())
        motion_mode_stop();

    axis_ef_stop();
    jog_stop();
    axis_ef_zone_stop();
    motor_boost_stop();
    test_ab_clear_config();
    motion_mode_clear_config();

    vTaskDelay(pdMS_TO_TICKS(200));
}

/*==============================================================================
 * 命令处理函数
 *============================================================================*/

static void handle_set_config(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    ESP_LOGI(TAG, "handle_set_config: len=%d", len);

    ESP_LOGW(TAG, "Config received, stopping all motion immediately...");

    stop_all_motion();

    ESP_LOGI(TAG, "All motion stopped, old config cleared");

    if (len < 3)
    {
        uint8_t resp[] = {0x00, 0x00, 0x00, 0x00};
        send_response(conn_handle, CMD_SET_CONFIG, resp, sizeof(resp));
        ESP_LOGW(TAG, "Config failed: invalid length");
        return;
    }

    uint8_t mode_id = data[2];
    uint8_t step_id = data[1];
    uint8_t speed_8bit = data[0];

    uint16_t speed = SPEED_MID;
    switch (speed_8bit)
    {
    case 40:
        speed = SPEED_LOW;
        break;
    case 120:
        speed = SPEED_MID;
        break;
    case 200:
        speed = SPEED_HIGH;
        break;
    default:
        ESP_LOGW(TAG, "Invalid speed: %d, using MID", speed_8bit);
        speed = SPEED_MID;
        break;
    }

    /* ---- 记忆区间：mode_id = 0x80 选中，START/STOP 启动/停止，speed 写入记忆区间档位 ---- */
    if (mode_id == MODE_ID_MEMORY_ZONE)
    {
        s_ef_selected = 0;
        s_mz_selected = true;

        uint8_t level = (speed == SPEED_LOW) ? 0 : ((speed == SPEED_HIGH) ? 2 : 1);
        axis_ef_zone_set_speed_level(level);

        uint8_t resp[4] = {0x01, mode_id, step_id, speed_8bit};
        send_response(conn_handle, CMD_SET_CONFIG, resp, sizeof(resp));
        ESP_LOGI(TAG, "selected memory zone (speed_level=%u), wait for START", level);
        return;
    }

    /* ---- 用户自设定行程：mode_id = 0x81~0x88 选中第 1~8 条 ---- */
    if (AXIS_EF_IS_USER_MODE(mode_id))
    {
        uint8_t idx = (uint8_t)(mode_id - AXIS_EF_MODE_BASE);
        s_ef_selected = idx;
        s_mz_selected = false;

        /* 配置里带的速度写成全局往返速度（step_id 对往返无意义，忽略） */
        axis_ef_set_speed(speed, 0);

        uint8_t resp[4] = {0x01, mode_id, step_id, speed_8bit};
        send_response(conn_handle, CMD_SET_CONFIG, resp, sizeof(resp));
        ESP_LOGI(TAG, "selected user route %u (global speed=%u), wait for START", idx, speed);
        return;
    }

    /* 选了预设模式，取消用户行程/记忆区间选中 */
    s_ef_selected = 0;
    s_mz_selected = false;

    uint8_t internal_step = (step_id == 0) ? 255 : (step_id - 1);
    bool success = motion_mode_set_config(mode_id, internal_step, speed);

    uint8_t resp[4];
    resp[0] = success ? 0x01 : 0x00;
    resp[1] = mode_id;
    resp[2] = step_id;
    resp[3] = speed_8bit;

    send_response(conn_handle, CMD_SET_CONFIG, resp, sizeof(resp));

    if (success)
    {
        ESP_LOGI(TAG, "Config OK: Mode=%d, Step=%d, Speed=%d", mode_id, step_id, speed);
    }
    else
    {
        ESP_LOGE(TAG, "Config failed");
    }
}

static void handle_start(uint16_t conn_handle)
{
    uint8_t resp[2];

    /* 启动其它运动前先停掉霍尔循环测试，避免抢 PWM */
    if (test_hall_cycle_is_running())
        test_hall_cycle_stop();

    /* ---- 用户自设定行程优先：SET_CONFIG 选过 0x81~0x88 就走这里 ---- */
    if (s_ef_selected != 0)
    {
        /* 停掉可能正在抢 PWM 的其它模块 */
        if (test_ab_is_running())
            test_ab_stop();
        if (test_hall_cycle_is_running())
            test_hall_cycle_stop();
        if (motion_mode_is_active())
            motion_mode_stop();
        motor_boost_stop();

        int rc = axis_ef_start(s_ef_selected);

        resp[0] = (rc == AXIS_EF_OK) ? 0x01 : 0x00;
        resp[1] = (uint8_t)rc;
        send_response(conn_handle, CMD_START, resp, sizeof(resp));

        if (rc == AXIS_EF_OK)
            ESP_LOGI(TAG, "user route %u started via CMD_START", s_ef_selected);
        else
            ESP_LOGW(TAG, "user route %u start failed: rc=%d (1=未示教 2=两点过近)",
                     s_ef_selected, rc);
        return;
    }

    /* ---- 记忆区间：SET_CONFIG 选过 0x80，或当前没有任何其它配置且已保存区间 ---- */
    if (axis_ef_zone_has_zone() &&
        (s_mz_selected ||
         (!test_ab_is_configured() && !motion_mode_get_config()->is_configured)))
    {
        preempt_all_motion_for_mz();
        int rc = axis_ef_zone_start();

        resp[0] = (rc == AXIS_EF_ZONE_OK) ? 0x01 : 0x00;
        resp[1] = (uint8_t)rc;
        send_response(conn_handle, CMD_START, resp, sizeof(resp));

        if (rc == AXIS_EF_ZONE_OK)
            ESP_LOGI(TAG, "memory zone started via CMD_START");
        else
            ESP_LOGW(TAG, "memory zone start failed via CMD_START: rc=%d (5=无区间 6=保护中)", rc);
        return;
    }

    if (test_ab_is_configured())
    {
        ESP_LOGI(TAG, "Starting TEST_AB mode via CMD_START");

        if (test_ab_is_running())
        {
            resp[0] = 0x00;
            resp[1] = 0x02;
            send_response(conn_handle, CMD_START, resp, sizeof(resp));
            ESP_LOGW(TAG, "TEST start failed: already running");
            return;
        }

        motor_abort_ramp = false;

        if (test_ab_start())
        {
            resp[0] = 0x01;
            resp[1] = 0x00;
            send_response(conn_handle, CMD_START, resp, sizeof(resp));
            ESP_LOGI(TAG, "TEST started via CMD_START");
        }
        else
        {
            resp[0] = 0x00;
            resp[1] = 0x03;
            send_response(conn_handle, CMD_START, resp, sizeof(resp));
            ESP_LOGE(TAG, "TEST start failed");
        }
        return;
    }

    const motion_config_t *cfg = motion_mode_get_config();

    if (!cfg->is_configured)
    {
        resp[0] = 0x00;
        resp[1] = 0x01;
        send_response(conn_handle, CMD_START, resp, sizeof(resp));
        ESP_LOGW(TAG, "Start failed: No config");
        return;
    }

    if (motion_mode_is_active())
    {
        resp[0] = 0x00;
        resp[1] = 0x02;
        send_response(conn_handle, CMD_START, resp, sizeof(resp));
        ESP_LOGW(TAG, "Start failed: Already running");
        return;
    }

    motor_abort_ramp = false;

    if (motion_mode_start_configured())
    {
        resp[0] = 0x01;
        resp[1] = 0x00;
        send_response(conn_handle, CMD_START, resp, sizeof(resp));
        ESP_LOGI(TAG, "Motion started");
    }
    else
    {
        resp[0] = 0x00;
        resp[1] = 0x03;
        send_response(conn_handle, CMD_START, resp, sizeof(resp));
        ESP_LOGE(TAG, "Start failed");
    }
}

static void handle_stop(uint16_t conn_handle)
{
    if (test_ab_is_running())
    {
        test_ab_stop();
    }
    if (test_hall_cycle_is_running())
    {
        test_hall_cycle_stop();
    }

    motion_mode_stop();
    axis_ef_stop();
    jog_stop();
    axis_ef_zone_stop();
    motor_boost_stop();

    send_ack(conn_handle, CMD_STOP);
    ESP_LOGI(TAG, "Motion stopped");
}

static void handle_get_config(uint16_t conn_handle)
{
    const motion_config_t *cfg = motion_mode_get_config();
    uint8_t resp[5];

    if (cfg->is_configured)
    {
        resp[0] = 0x01;
        resp[1] = cfg->mode_id;
        resp[2] = (cfg->step_index == 255) ? 0 : (cfg->step_index + 1);
        resp[3] = cfg->speed;
        resp[4] = motion_mode_is_active() ? 0x01 : 0x00;
    }
    else
    {
        memset(resp, 0, sizeof(resp));
    }

    send_response(conn_handle, CMD_GET_CONFIG, resp, sizeof(resp));
}

static void handle_clear_config(uint16_t conn_handle)
{
    motion_mode_clear_config();

    send_ack(conn_handle, CMD_CLEAR_CONFIG);
    ESP_LOGI(TAG, "Config cleared");
}

static void handle_set_speed(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    uint8_t resp[2];

    if (len < 1)
    {
        resp[0] = 0x00;
        resp[1] = 0x01;
        send_response(conn_handle, CMD_SET_SPEED, resp, sizeof(resp));
        return;
    }

    uint8_t speed = data[0];
    uint16_t actual_speed = 0;
    const char *speed_name = "UNKNOWN";

    switch (speed)
    {
    case 0:
        actual_speed = SPEED_LOW;
        speed_name = "LOW";
        break;
    case 1:
        actual_speed = SPEED_MID;
        speed_name = "MID";
        break;
    case 2:
        actual_speed = SPEED_HIGH;
        speed_name = "HIGH";
        break;
    default:
        resp[0] = 0x01;
        resp[1] = 0x00;
        send_response(conn_handle, CMD_SET_SPEED, resp, sizeof(resp));
        return;
    }

    ESP_LOGI(TAG, "Set speed: %s (%d)", speed_name, actual_speed);

    motion_mode_set_current_speed(actual_speed);

    /* 记忆区间运行/设定中：0x0205 调速同步到记忆区间档位（保持设定速度档位） */
    if (axis_ef_zone_is_running() || axis_ef_zone_is_setting())
        axis_ef_zone_set_speed_level(speed);

    if (test_ab_is_running())
    {
        test_ab_set_speed(actual_speed);
        resp[0] = 0x01;
        resp[1] = 0x00;
        send_response(conn_handle, CMD_SET_SPEED, resp, sizeof(resp));
        ESP_LOGI(TAG, "TEST speed changed to: %s (%d)", speed_name, actual_speed);
        return;
    }

    if (motion_mode_is_active())
    {
        bool success = motion_mode_set_running_speed(actual_speed);
        if (success)
        {
            resp[0] = 0x01;
            resp[1] = 0x00;
            ESP_LOGI(TAG, "Motion mode speed changed to: %s (%d)", speed_name, actual_speed);
        }
        else
        {
            resp[0] = 0x00;
            resp[1] = 0x03;
            ESP_LOGW(TAG, "Speed change failed");
        }
        send_response(conn_handle, CMD_SET_SPEED, resp, sizeof(resp));
        return;
    }

    motor_boost_status_t st;
    motor_boost_get_status(&st);
    if (st.is_running)
    {
        motor_boost_set_target_pwm(actual_speed);
        motion_mode_set_current_speed(actual_speed);

        resp[0] = 0x01;
        resp[1] = 0x00;
        send_response(conn_handle, CMD_SET_SPEED, resp, sizeof(resp));
        ESP_LOGI(TAG, "Manual speed changed to: %s (%d)", speed_name, actual_speed);
        return;
    }

    resp[0] = 0x01;
    resp[1] = 0x00;
    send_response(conn_handle, CMD_SET_SPEED, resp, sizeof(resp));
    ESP_LOGI(TAG, "Speed recorded (motor stopped): %s (%d)", speed_name, actual_speed);
}

/*==============================================================================
 * TEST 模式命令处理
 *============================================================================*/

static void handle_test_config(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    ESP_LOGI(TAG, "handle_test_config: len=%d", len);

    uint16_t speed = TEST_AB_DEFAULT_SPEED;

    if (len >= 2)
    {
        speed = ((uint16_t)data[0] << 8) | data[1];
        ESP_LOGI(TAG, "Speed from data: %d", speed);
    }

    /* TEST 正在运行时重复下发配置：只更新速度，不打断往复运动 */
    if (test_ab_is_running())
    {
        test_ab_set_speed(speed);

        uint8_t resp[3];
        resp[0] = 0x01;
        resp[1] = (speed >> 8) & 0xFF;
        resp[2] = speed & 0xFF;
        send_response(conn_handle, CMD_TEST_CONFIG, resp, sizeof(resp));
        ESP_LOGI(TAG, "TEST running, speed updated to %d (no stop)", speed);
        return;
    }

    ESP_LOGW(TAG, "TEST config received, stopping all motion immediately...");

    stop_all_motion();
    s_mz_selected = false;

    ESP_LOGI(TAG, "All motion stopped, old config cleared");

    test_ab_configure(speed);
    test_mode_configured = true;

    uint8_t resp[3];
    resp[0] = 0x01;
    resp[1] = (speed >> 8) & 0xFF;
    resp[2] = speed & 0xFF;

    send_response(conn_handle, CMD_TEST_CONFIG, resp, sizeof(resp));
    ESP_LOGI(TAG, "TEST mode configured, speed=%d", speed);
}

static void handle_test_start(uint16_t conn_handle)
{
    uint8_t resp[2];

    if (!test_mode_configured)
    {
        resp[0] = 0x00;
        resp[1] = 0x01;
        send_response(conn_handle, CMD_TEST_START, resp, sizeof(resp));
        ESP_LOGW(TAG, "TEST start failed: not configured");
        return;
    }

    if (test_ab_is_running())
    {
        resp[0] = 0x00;
        resp[1] = 0x02;
        send_response(conn_handle, CMD_TEST_START, resp, sizeof(resp));
        ESP_LOGW(TAG, "TEST start failed: already running");
        return;
    }

    motor_abort_ramp = false;

    if (test_ab_start())
    {
        resp[0] = 0x01;
        resp[1] = 0x00;
        send_response(conn_handle, CMD_TEST_START, resp, sizeof(resp));
        ESP_LOGI(TAG, "TEST started");
    }
    else
    {
        resp[0] = 0x00;
        resp[1] = 0x03;
        send_response(conn_handle, CMD_TEST_START, resp, sizeof(resp));
        ESP_LOGE(TAG, "TEST start failed");
    }
}

static void handle_test_stop(uint16_t conn_handle)
{
    test_ab_stop();
    test_hall_cycle_stop();
    motor_abort_ramp = false;

    send_ack(conn_handle, CMD_TEST_STOP);
    ESP_LOGI(TAG, "TEST stopped");
}

/* 霍尔行程测试：content = dir(1) + pulses(2 大端)，pulses=0 表示停止
 * 回包 [结果, 0x00]；结果 0x01=已启动/已停止，0x00=参数错或忙 */
static void handle_test_hall_travel(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    uint8_t resp[2] = {0x00, 0x01};

    if (len < 3)
    {
        ESP_LOGW(TAG, "hall travel: bad len %u (need 3)", len);
        send_response(conn_handle, CMD_TEST_HALL_TRAVEL, resp, sizeof(resp));
        return;
    }

    bool forward = (data[0] != 0);
    uint32_t pulses = ((uint32_t)data[1] << 8) | data[2];

    if (pulses == 0)
    {
        test_hall_travel_stop();
        resp[0] = 0x01;
        resp[1] = 0x00;
    }
    else
    {
        if (test_hall_cycle_is_running())
            test_hall_cycle_stop();
        int rc = test_hall_travel_start(pulses, forward);
        resp[0] = (rc == 0) ? 0x01 : 0x00;
        resp[1] = (rc == 0) ? 0x00 : 0x02;
    }

    send_response(conn_handle, CMD_TEST_HALL_TRAVEL, resp, sizeof(resp));
    ESP_LOGI(TAG, "hall travel cmd: %s %lu pulses, rc=%u",
             forward ? "FWD" : "REV", (unsigned long)pulses, resp[0]);
}

/* 霍尔往返循环测试（新增，不影响旧测试）：
 *   content = action(1)：1=启动（前进8脉冲→后退8脉冲循环），0=停止
 *   回包 [结果, 错误码]：0x01,0x00 成功；0x00,0x01 参数错；0x00,0x02 忙/失败 */
static void handle_test_hall_cycle(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    uint8_t resp[2] = {0x00, 0x01};

    if (len < 1)
    {
        ESP_LOGW(TAG, "hall cycle: bad len %u (need 1)", len);
        send_response(conn_handle, CMD_TEST_HALL_CYCLE, resp, sizeof(resp));
        return;
    }

    if (data[0] == 0)
    {
        test_hall_cycle_stop();
        resp[0] = 0x01;
        resp[1] = 0x00;
        ESP_LOGI(TAG, "hall cycle cmd: STOP");
    }
    else
    {
        /* 启动前停掉其它会抢 PWM 的模块，不影响旧测试代码本身 */
        stop_other_motion();
        test_hall_travel_stop();
        vTaskDelay(pdMS_TO_TICKS(50));

        int rc = test_hall_cycle_start();
        resp[0] = (rc == 0) ? 0x01 : 0x00;
        resp[1] = (rc == 0) ? 0x00 : 0x02;
        ESP_LOGI(TAG, "hall cycle cmd: START rc=%d", rc);
    }

    send_response(conn_handle, CMD_TEST_HALL_CYCLE, resp, sizeof(resp));
}

/* 直接启动跑步模式：content = step(1) + speed(2 大端)
 *   step  : 0=全部 9 步，1~9=指定步
 *   speed : 0=使用该步默认速度
 * 跑步模式本身就是 cm 表换算成脉冲后闭环行进（steps_running 的脉冲字段仅兼容兜底）。
 * 回包 [结果, 错误码]；结果 0x01=已启动，0x00=参数错/忙 */
static void handle_test_running_pulse(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    uint8_t resp[2] = {0x00, 0x01};

    if (len < 3)
    {
        ESP_LOGW(TAG, "running pulse: bad len %u (need 3)", len);
        send_response(conn_handle, CMD_TEST_RUNNING_PULSE, resp, sizeof(resp));
        return;
    }

    uint8_t step = data[0];
    uint16_t speed = ((uint16_t)data[1] << 8) | data[2];

    /* 先停掉其它可能抢 PWM 的模块 */
    if (test_ab_is_running())
        test_ab_stop();
    if (test_hall_cycle_is_running())
        test_hall_cycle_stop();
    if (motion_mode_is_active())
        motion_mode_stop();
    axis_ef_stop();
    jog_stop();
    axis_ef_zone_stop();
    motor_boost_stop();
    vTaskDelay(pdMS_TO_TICKS(100));

    if (step > motion_mode_get_step_count(0))
    {
        ESP_LOGW(TAG, "running pulse: step %u out of range (0~%u)", step,
                 motion_mode_get_step_count(0));
        resp[0] = 0x00;
        resp[1] = 0x01;
        send_response(conn_handle, CMD_TEST_RUNNING_PULSE, resp, sizeof(resp));
        return;
    }

    bool ok = (step == 0) ? motion_mode_start_full(0, speed)
                          : motion_mode_start_step(0, (uint8_t)(step - 1), speed);

    if (!ok)
    {
        resp[0] = 0x00;
        resp[1] = 0x02;
        send_response(conn_handle, CMD_TEST_RUNNING_PULSE, resp, sizeof(resp));
        ESP_LOGE(TAG, "running pulse start failed");
        return;
    }

    resp[0] = 0x01;
    resp[1] = 0x00;
    send_response(conn_handle, CMD_TEST_RUNNING_PULSE, resp, sizeof(resp));
    ESP_LOGI(TAG, "RUNNING pulse test started: step=%u speed=%u", step, speed);
}

/*==============================================================================
 * E/F 点示教与往返命令处理
 *============================================================================*/

/* 统一响应格式：resp[0]=0x01 成功 / 0x00 失败，resp[1]=错误码(AXIS_EF_ERR_*) */
static void send_ef_result(uint16_t conn_handle, uint16_t cmd, int rc)
{
    uint8_t resp[2];
    resp[0] = (rc == AXIS_EF_OK) ? 0x01 : 0x00;
    resp[1] = (uint8_t)rc;
    send_response(conn_handle, cmd, resp, sizeof(resp));
}

/* 从 content 取行程编号：缺省或非法一律按 1 号处理，保证 APP 少传也能用 */
static uint8_t ef_parse_index(uint8_t *data, uint8_t len)
{
    if (len >= 1 && data[0] >= 1 && data[0] <= AXIS_EF_MAX_ROUTES)
        return data[0];
    return 1;
}

static void handle_ef_teach(uint16_t conn_handle, uint16_t cmd, bool is_e, uint8_t *data, uint8_t len)
{
    uint8_t idx = ef_parse_index(data, len);
    int rc = is_e ? axis_ef_teach_e(idx) : axis_ef_teach_f(idx);

    send_ef_result(conn_handle, cmd, rc);
    ESP_LOGI(TAG, "route %u teach %s done, pos=%ld", idx, is_e ? "E" : "F",
             (long)axis_ef_get_pos());
}

static void handle_ef_start(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    uint8_t idx = ef_parse_index(data, len);

    /* 未示教：直接拒绝，不动作，也不打断其它模式 */
    if (!axis_ef_is_e_taught(idx) || !axis_ef_is_f_taught(idx))
    {
        send_ef_result(conn_handle, CMD_EF_START, AXIS_EF_ERR_NOT_TAUGHT);
        ESP_LOGW(TAG, "route %u start rejected: not taught", idx);
        return;
    }

    /* 先停掉可能正在抢 PWM 的其它模块 */
    stop_other_motion();

    /* 记住本次选中的行程，之后发 0x0201 START 也能直接重启同一行程 */
    s_ef_selected = idx;
    s_mz_selected = false;

    int rc = axis_ef_start(idx);
    send_ef_result(conn_handle, CMD_EF_START, rc);

    if (rc != AXIS_EF_OK)
        ESP_LOGW(TAG, "route %u start rejected: rc=%d (1=未示教 2=两点过近)", idx, rc);
    else
        ESP_LOGI(TAG, "route %u started", idx);
}

static void handle_ef_stop(uint16_t conn_handle)
{
    axis_ef_stop();
    send_ef_result(conn_handle, CMD_EF_STOP, AXIS_EF_OK);
    ESP_LOGI(TAG, "EF stopped at current pos");
}

/* 速度是全局的，不绑定行程。
 * content 两种写法：
 *   1 字节：0/1/2 = 低/中/高（推荐）
 *   2 字节：sp_ef(大端，500/700/900)，两向同速
 *   4 字节：sp_ef(2) + sp_fe(2)，分别设置
 */
static void handle_ef_set_speed(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    int rc;

    if (len == 1)
    {
        rc = axis_ef_set_speed_level(data[0]);
        send_ef_result(conn_handle, CMD_EF_SET_SPEED, rc);
        if (rc == AXIS_EF_OK)
            ESP_LOGI(TAG, "global speed level=%u -> %u/%u", data[0],
                     axis_ef_get_speed_ef(), axis_ef_get_speed_fe());
        else
            ESP_LOGW(TAG, "speed level rejected: %u (only 0/1/2)", data[0]);
        return;
    }

    if (len >= 2)
    {
        uint16_t sp_ef = (uint16_t)((data[0] << 8) | data[1]);
        uint16_t sp_fe = (len >= 4) ? (uint16_t)((data[2] << 8) | data[3]) : 0;

        rc = axis_ef_set_speed(sp_ef, sp_fe);
        send_ef_result(conn_handle, CMD_EF_SET_SPEED, rc);
        if (rc == AXIS_EF_OK)
            ESP_LOGI(TAG, "global speed: E->F=%u F->E=%u",
                     axis_ef_get_speed_ef(), axis_ef_get_speed_fe());
        else
            ESP_LOGW(TAG, "speed rejected: %u/%u (only 500/700/900)", sp_ef, sp_fe);
        return;
    }

    send_ef_result(conn_handle, CMD_EF_SET_SPEED, AXIS_EF_ERR_PARAM);
}

/* content: idx(1，可省=1，只决定 flags 查哪条)
 * → 响应 flags(1) sp_ef(2，全局) sp_fe(2，全局) active(1) = 6B */
static void handle_ef_get_info(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    uint8_t idx = ef_parse_index(data, len);
    uint16_t sp_ef = axis_ef_get_speed_ef();
    uint16_t sp_fe = axis_ef_get_speed_fe();
    uint8_t resp[6];

    resp[0] = axis_ef_get_flags(idx);
    resp[1] = (sp_ef >> 8) & 0xFF;
    resp[2] = sp_ef & 0xFF;
    resp[3] = (sp_fe >> 8) & 0xFF;
    resp[4] = sp_fe & 0xFF;
    resp[5] = axis_ef_get_active_index();

    send_response(conn_handle, CMD_EF_GET_INFO, resp, sizeof(resp));
    ESP_LOGI(TAG, "route %u info: flags=0x%02X sp_ef=%u sp_fe=%u active=%u",
             idx, resp[0], sp_ef, sp_fe, resp[5]);
}

/* content: idx(1，可省=1) → 响应 E(int32 LE) F(int32 LE) = 8B */
static void handle_ef_get_points(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    uint8_t idx = ef_parse_index(data, len);
    int32_t e = axis_ef_get_point_e(idx);
    int32_t f = axis_ef_get_point_f(idx);
    uint8_t resp[8];

    memcpy(&resp[0], &e, 4);
    memcpy(&resp[4], &f, 4);

    send_response(conn_handle, CMD_EF_GET_POINTS, resp, sizeof(resp));
    ESP_LOGI(TAG, "route %u points: E=%ld F=%ld", idx, (long)e, (long)f);
}

/* content: idx(1)，0 或省略 = 清除全部 */
static void handle_ef_clear(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    uint8_t idx = 0;
    if (len >= 1 && data[0] <= AXIS_EF_MAX_ROUTES)
        idx = data[0];

    if (idx == 0 || idx == s_ef_selected)
        s_ef_selected = 0;

    axis_ef_clear(idx);
    send_ef_result(conn_handle, CMD_EF_CLEAR, AXIS_EF_OK);
    ESP_LOGI(TAG, "EF cleared: %s", idx == 0 ? "all" : "one");
}

/*==============================================================================
 * 记忆区间（Memory Zone）命令处理
 *============================================================================*/

/* 统一响应：resp[0]=0x01 成功 / 0x00 失败，resp[1]=错误码 AXIS_EF_ZONE_ERR_* */
static void send_mz_result(uint16_t conn_handle, uint16_t cmd, int rc)
{
    uint8_t resp[2];
    resp[0] = (rc == AXIS_EF_ZONE_OK) ? 0x01 : 0x00;
    resp[1] = (uint8_t)rc;
    send_response(conn_handle, cmd, resp, sizeof(resp));
}

/* 接管电机前停掉所有可能抢 PWM 的模块（保留各自配置） */
static void preempt_all_motion_for_mz(void)
{
    if (test_ab_is_running())
        test_ab_stop();
    if (test_hall_cycle_is_running())
        test_hall_cycle_stop();
    if (motion_mode_is_active())
        motion_mode_stop();
    axis_ef_stop();
    jog_stop();
    motor_boost_stop();
    vTaskDelay(pdMS_TO_TICKS(100));
}

/* 0x0512 标记起点（取当前位置） */
static void handle_mz_mark_start(uint16_t conn_handle)
{
    int rc = axis_ef_zone_mark_start();
    send_mz_result(conn_handle, CMD_MZ_MARK_START, rc);
    ESP_LOGI(TAG, "memory zone mark START rc=%d", rc);
}

/* 0x0513 标记终点（取当前位置） */
static void handle_mz_mark_end(uint16_t conn_handle)
{
    int rc = axis_ef_zone_mark_end();
    send_mz_result(conn_handle, CMD_MZ_MARK_END, rc);
    ESP_LOGI(TAG, "memory zone mark END rc=%d", rc);
}

/* 0x0514 确认保存并切换自动往复（区间过短返回 3） */
static void handle_mz_confirm(uint16_t conn_handle)
{
    /* 停止 TEST_AB 等其它可能抢 PWM 的运动（其余模块由模块内部停） */
    if (test_ab_is_running())
        test_ab_stop();
    if (test_hall_cycle_is_running())
        test_hall_cycle_stop();

    int rc = axis_ef_zone_confirm();
    if (rc == AXIS_EF_ZONE_OK)
    {
        /* 记忆区间成为当前选中模式，后续 0x0201 START / 0x0202 STOP 控制它 */
        s_ef_selected = 0;
        s_mz_selected = true;
    }

    send_mz_result(conn_handle, CMD_MZ_CONFIRM, rc);
    if (rc == AXIS_EF_ZONE_ERR_TOO_SHORT)
        ESP_LOGW(TAG, "memory zone confirm rejected: zone too short (区间过短)");
    else
        ESP_LOGI(TAG, "memory zone confirm rc=%d (区间已记忆 on OK)", rc);
}

/* 0x0515 丢弃本次标记（不保存）：保留原区间 */
static void handle_mz_cancel(uint16_t conn_handle)
{
    int rc = axis_ef_zone_cancel();
    send_mz_result(conn_handle, CMD_MZ_CANCEL, rc);
    ESP_LOGI(TAG, "memory zone cancel rc=%d (old zone kept)", rc);
}

/* 0x0516 设置速度档位：data[0] = 0/1/2 */
static void handle_mz_set_speed(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    if (len < 1)
    {
        send_mz_result(conn_handle, CMD_MZ_SET_SPEED, AXIS_EF_ZONE_ERR_PARAM);
        return;
    }
    int rc = axis_ef_zone_set_speed_level(data[0]);
    send_mz_result(conn_handle, CMD_MZ_SET_SPEED, rc);
    ESP_LOGI(TAG, "memory zone speed level=%u rc=%d", data[0], rc);
}

/* 0x0517 清除已保存区间 */
static void handle_mz_clear(uint16_t conn_handle)
{
    int rc = axis_ef_zone_clear();
    if (rc == AXIS_EF_ZONE_OK)
        s_mz_selected = false;
    send_mz_result(conn_handle, CMD_MZ_CLEAR, rc);
    ESP_LOGI(TAG, "memory zone clear rc=%d", rc);
}

/*==============================================================================
 * 协议解析
 *============================================================================*/

static void parse_protocol_frame(uint16_t conn_handle, uint8_t *data, uint16_t len)
{
    if (len < 7)
    {
        ESP_LOGW(TAG, "Frame too short: %d", len);
        return;
    }

    if (data[0] != FRAME_HEADER_1 || data[1] != FRAME_HEADER_2)
    {
        ESP_LOGW(TAG, "Invalid header");
        return;
    }

    if (data[len - 1] != FRAME_TAIL)
    {
        ESP_LOGW(TAG, "Invalid tail");
        return;
    }

    uint8_t received_checksum = data[len - 2];
    uint8_t calculated_checksum = calc_checksum(data, len - 2);

    if (received_checksum != calculated_checksum)
    {
        ESP_LOGW(TAG, "Checksum error: got 0x%02X, expected 0x%02X", received_checksum, calculated_checksum);
        return;
    }

    uint16_t frame_len = data[2] | (data[3] << 8);
    uint16_t cmd = data[4] | (data[5] << 8);
    uint8_t *content = &data[6];
    uint8_t content_len = frame_len - 2;

    ESP_LOGI(TAG, "Frame: cmd=0x%04X, len=%d", cmd, content_len);

    switch (cmd)
    {
    case CMD_SET_CONFIG:
        handle_set_config(conn_handle, content, content_len);
        break;
    case CMD_START:
        motor_abort_ramp = false;
        if (axis_ef_is_running())
        {
            ESP_LOGW(TAG, "CMD_START preempts EF run");
            axis_ef_stop();
        }
        /* 记忆区间只停往复，不退出设定模式；其它模式启动前统一抢占 */
        axis_ef_zone_stop();
        handle_start(conn_handle);
        break;
    case CMD_STOP:
        handle_stop(conn_handle);
        motor_abort_ramp = false;
        break;
    case CMD_GET_CONFIG:
        handle_get_config(conn_handle);
        break;
    case CMD_CLEAR_CONFIG:
        handle_clear_config(conn_handle);
        break;
    case CMD_SET_SPEED:
        handle_set_speed(conn_handle, content, content_len);
        break;
    case CMD_MOTOR_FORWARD:
        ESP_LOGI(TAG, "CMD: CONTINUOUS FORWARD (LOW), until STOP");
        motor_direct(conn_handle, cmd, true, SPEED_LOW);
        break;
    case CMD_MOTOR_BACKWARD:
        ESP_LOGI(TAG, "CMD: CONTINUOUS BACKWARD (LOW), until STOP");
        motor_direct(conn_handle, cmd, false, SPEED_LOW);
        break;
    case CMD_JOG_SET_DIST:
        handle_jog_set_dist(conn_handle, content, content_len);
        break;
    case CMD_MOTOR_STOP:
        ESP_LOGI(TAG, "CMD: MOTOR STOP");
        test_hall_cycle_stop();
        jog_stop();
        axis_ef_stop();
        axis_ef_zone_stop();
        motor_boost_stop();
        motor_stop();
        send_ack(conn_handle, cmd);
        break;
    case CMD_MOTOR_TEST_LOW:
        ESP_LOGI(TAG, "CMD: TEST LOW");
        motor_direct(conn_handle, cmd, true, SPEED_LOW);
        break;
    case CMD_MOTOR_TEST_MID:
        ESP_LOGI(TAG, "CMD: TEST MID");
        motor_direct(conn_handle, cmd, true, SPEED_MID);
        break;
    case CMD_MOTOR_TEST_HIGH:
        ESP_LOGI(TAG, "CMD: TEST HIGH");
        motor_direct(conn_handle, cmd, true, SPEED_HIGH);
        break;

    case CMD_TEST_CONFIG:
        handle_test_config(conn_handle, content, content_len);
        break;
    case CMD_TEST_START:
        motor_abort_ramp = false;
        if (test_hall_cycle_is_running())
            test_hall_cycle_stop();
        if (axis_ef_is_running())
        {
            ESP_LOGW(TAG, "CMD_TEST_START preempts EF run");
            axis_ef_stop();
        }
        axis_ef_zone_stop();
        jog_stop();
        handle_test_start(conn_handle);
        break;
    case CMD_TEST_STOP:
        handle_test_stop(conn_handle);
        motor_abort_ramp = false;
        break;
    case CMD_TEST_HALL_TRAVEL:
        handle_test_hall_travel(conn_handle, content, content_len);
        break;
    case CMD_TEST_HALL_CYCLE:
        handle_test_hall_cycle(conn_handle, content, content_len);
        break;
    case CMD_TEST_RUNNING_PULSE:
        handle_test_running_pulse(conn_handle, content, content_len);
        break;

    /* ---------------- E/F 点示教与往返 ---------------- */
    case CMD_EF_SET_SPEED:
        handle_ef_set_speed(conn_handle, content, content_len);
        break;
    case CMD_EF_TEACH_E:
        handle_ef_teach(conn_handle, cmd, true, content, content_len);
        break;
    case CMD_EF_TEACH_F:
        handle_ef_teach(conn_handle, cmd, false, content, content_len);
        break;
    case CMD_EF_START:
        handle_ef_start(conn_handle, content, content_len);
        break;
    case CMD_EF_STOP:
        handle_ef_stop(conn_handle);
        break;
    case CMD_EF_GET_INFO:
        handle_ef_get_info(conn_handle, content, content_len);
        break;
    case CMD_EF_GET_POINTS:
        handle_ef_get_points(conn_handle, content, content_len);
        break;
    case CMD_EF_CLEAR:
        handle_ef_clear(conn_handle, content, content_len);
        break;

    /* ---------------- 记忆区间 Memory Zone ---------------- */
    case CMD_MZ_MARK_START:
        handle_mz_mark_start(conn_handle);
        break;
    case CMD_MZ_MARK_END:
        handle_mz_mark_end(conn_handle);
        break;
    case CMD_MZ_CONFIRM:
        handle_mz_confirm(conn_handle);
        break;
    case CMD_MZ_CANCEL:
        handle_mz_cancel(conn_handle);
        break;
    case CMD_MZ_SET_SPEED:
        handle_mz_set_speed(conn_handle, content, content_len);
        break;
    case CMD_MZ_CLEAR:
        handle_mz_clear(conn_handle);
        break;

    default:
        ESP_LOGW(TAG, "Unknown cmd: 0x%04X", cmd);
        break;
    }
}

/*==============================================================================
 * GATT 访问回调
 *============================================================================*/

static int cmd_chr_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR)
    {
        if (ctxt->om && ctxt->om->om_len > 0)
        {
            uint8_t *data = ctxt->om->om_data;
            int len = ctxt->om->om_len;
            if (len < sizeof(cmd_chr_val))
            {
                memcpy(cmd_chr_val, data, len);
            }
            parse_protocol_frame(conn_handle, data, len);
        }
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static int notify_chr_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    switch (ctxt->op)
    {
    case BLE_GATT_ACCESS_OP_READ_DSC:
        if (attr_handle == notify_chr_val_handle + 1)
        {
            int rc = os_mbuf_append(ctxt->om, &notify_cccd_val, sizeof(notify_cccd_val));
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        break;
    case BLE_GATT_ACCESS_OP_WRITE_DSC:
        if (attr_handle == notify_chr_val_handle + 1)
        {
            if (ctxt->om && ctxt->om->om_len >= sizeof(uint16_t))
            {
                memcpy(&notify_cccd_val, ctxt->om->om_data, sizeof(uint16_t));
                ESP_LOGI(TAG, "CCCD updated: 0x%04X", notify_cccd_val);
            }
            break;
        }
    default:
        break;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

/*==============================================================================
 * 公共函数
 *============================================================================*/

void send_notification(uint16_t conn_handle, uint8_t *data, uint16_t len)
{
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE)
        return;

    struct ble_gap_conn_desc desc;
    if (ble_gap_conn_find(conn_handle, &desc) != 0)
        return;

    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (om == NULL)
        return;

    int rc = ble_gatts_notify_custom(conn_handle, notify_chr_val_handle, om);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "Notify failed, rc=%d", rc);
        os_mbuf_free(om);
    }
    else
    {
        ESP_LOGD(TAG, "Notify sent: %d bytes", len);
    }
}

void send_motion_status(uint16_t conn_handle, const char *status)
{
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE)
        return;

    struct ble_gap_conn_desc desc;
    if (ble_gap_conn_find(conn_handle, &desc) != 0)
        return;

    uint32_t now = esp_timer_get_time() / 1000;

    if (now - last_send_time < MIN_SEND_INTERVAL_MS)
        return;

    if (strcmp(status, "Alive") == 0)
    {
        if (now - last_heartbeat_time < HEARTBEAT_INTERVAL_MS)
            return;
        last_heartbeat_time = now;
    }

    if (strncmp(status, "Loop:", 5) == 0 || strncmp(status, "Start", 5) == 0 || strncmp(status, "P:", 2) == 0)
    {
        if (now - last_progress_time < PROGRESS_INTERVAL_MS)
            return;
        last_progress_time = now;
    }

    last_send_time = now;
    send_notification(conn_handle, (uint8_t *)status, strlen(status));
}

void gatt_set_connection(uint16_t conn_handle)
{
    current_conn_handle = conn_handle;
    if (conn_handle != BLE_HS_CONN_HANDLE_NONE)
    {
        uint32_t now = esp_timer_get_time() / 1000;
        last_heartbeat_time = now;
        last_progress_time = now;
        last_send_time = now;
        heartbeat_counter = 0;
        ESP_LOGI(TAG, "Connection set, handle=%d", conn_handle);
    }
    else
    {
        ESP_LOGI(TAG, "Connection cleared");
    }
}

bool gatt_is_connected(void)
{
    if (current_conn_handle == BLE_HS_CONN_HANDLE_NONE)
        return false;
    struct ble_gap_conn_desc desc;
    return (ble_gap_conn_find(current_conn_handle, &desc) == 0);
}

void send_smart_heartbeat(uint16_t conn_handle)
{
    heartbeat_counter++;
    if (heartbeat_counter % MAX_HEARTBEAT_COUNT == 0)
    {
        send_motion_status(conn_handle, "Alive");
    }
}

void send_progress_status(uint16_t conn_handle, int loop_count, int progress)
{
    char status[32];
    snprintf(status, sizeof(status), "Loop:%d %d%%", loop_count, progress);
    send_motion_status(conn_handle, status);
}

void gatt_svr_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg)
{
    (void)ctxt;
    (void)arg;
}

void gatt_svr_subscribe_cb(struct ble_gap_event *event) { (void)event; }

int gatt_svc_init(void)
{
    int rc;

    ble_svc_gatt_init();

    rc = ble_gatts_count_cfg(gatt_svr_svcs);
    if (rc != 0)
        return rc;

    rc = ble_gatts_add_svcs(gatt_svr_svcs);
    if (rc != 0)
        return rc;

    ESP_LOGI(TAG, "GATT initialized");
    return 0;
}