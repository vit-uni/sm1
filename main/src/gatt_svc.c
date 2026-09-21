/**
 * @file gatt_svc.c
 * @brief GATT服务实现文件
 */

#include "gatt_svc.h"
#include "adc.h"
#include "common.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "motion_mode.h"
#include "motor.h"
#include "test.h" // ⭐ 新增：TEST 模块
#include <stdlib.h>
#include <string.h>

/*==============================================================================
 * 日志标签 (覆盖 common.h 中的 TAG)
 *============================================================================*/
#undef TAG
#define TAG "GATT"

/*==============================================================================
 * PWM 配置
 *============================================================================*/
#define PWM_SPEED_MODE LEDC_LOW_SPEED_MODE
#define PWM_CHANNEL LEDC_CHANNEL_0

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

extern uint16_t current_conn_handle;
extern volatile bool motor_abort_ramp;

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

#define CMD_MOTOR_FORWARD 0x02FD
#define CMD_MOTOR_BACKWARD 0x02FE
#define CMD_MOTOR_STOP 0x02FF

#define CMD_MOTOR_TEST_LOW 0x02F0
#define CMD_MOTOR_TEST_MID 0x02F1
#define CMD_MOTOR_TEST_HIGH 0x02F2

// ⭐ TEST 模式命令
#define CMD_TEST_CONFIG 0x0301 // 配置为 TEST 模式
#define CMD_TEST_START 0x0302  // 启动 TEST（独立命令，不与现有 CMD_START 冲突）
#define CMD_TEST_STOP 0x0303   // 停止 TEST

/*==============================================================================
 * ⭐ TEST 模式状态
 *============================================================================*/
static bool test_mode_configured = false; // 是否配置为 TEST 模式

/*==============================================================================
 * 私有函数声明
 *============================================================================*/
static int cmd_chr_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg);
static int notify_chr_access(uint16_t conn_handle, uint16_t attr_handle, struct ble_gatt_access_ctxt *ctxt, void *arg);
static uint8_t calc_checksum(uint8_t *data, uint16_t len);
static void send_response(uint16_t conn_handle, uint16_t cmd, uint8_t *content, uint8_t content_len);
static void handle_set_config(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void handle_start(uint16_t conn_handle);
static void handle_stop(uint16_t conn_handle);
static void handle_get_config(uint16_t conn_handle);
static void handle_clear_config(uint16_t conn_handle);
static void handle_set_speed(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void parse_protocol_frame(uint16_t conn_handle, uint8_t *data, uint16_t len);

/* ⭐ TEST 模式处理函数 */
static void handle_test_config(uint16_t conn_handle, uint8_t *data, uint8_t len);
static void handle_test_start(uint16_t conn_handle);
static void handle_test_stop(uint16_t conn_handle);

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

/*==============================================================================
 * 命令处理函数
 *============================================================================*/

static void handle_set_config(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    ESP_LOGI(TAG, "handle_set_config: len=%d", len);

    /* ⭐⭐⭐ 1. 无论电机处于什么状态，立即停止 */
    ESP_LOGW(TAG, "Config received, stopping all motion immediately...");

    /* 停止 TEST 模式（如果正在运行） */
    if (test_ab_is_running())
    {
        test_ab_stop();
    }

    /* 停止运动模式（如果正在运行） */
    if (motion_mode_is_active())
    {
        motion_mode_stop();
    }

    /* ⭐ 强制停止电机（PWM=0） */
    motor_stop();

    /* ⭐ 清除 TEST 配置（互斥） */
    test_ab_clear_config();

    /* ⭐ 清除运动模式配置（旧配置） */
    motion_mode_clear_config();

    /* 等待电机完全停止 */
    vTaskDelay(pdMS_TO_TICKS(200));

    ESP_LOGI(TAG, "All motion stopped, old config cleared");

    /* ⭐⭐⭐ 2. 解析新配置 */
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

    /* ⭐ 1. 优先检查 TEST 模式是否已配置 */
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

    /* ⭐ 2. 否则走运动模式 */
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

    // 停止 TEST 模式（如果正在运行）
    if (test_ab_is_running())
    {
        test_ab_stop();
    }

    motion_mode_stop();
    motor_stop();
    // motor_abort_ramp = false;

    uint8_t resp[1] = {0x01};
    send_response(conn_handle, CMD_STOP, resp, sizeof(resp));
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

    uint8_t resp[1] = {0x01};
    send_response(conn_handle, CMD_CLEAR_CONFIG, resp, sizeof(resp));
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

    /* ⭐ 1. 更新运动模式当前速度 */
    motion_mode_set_current_speed(actual_speed);

    /* ⭐ 2. TEST 模式在运行 */
    if (test_ab_is_running())
    {
        test_ab_set_speed(actual_speed);
        resp[0] = 0x01;
        resp[1] = 0x00;
        send_response(conn_handle, CMD_SET_SPEED, resp, sizeof(resp));
        ESP_LOGI(TAG, "TEST speed changed to: %s (%d)", speed_name, actual_speed);
        return;
    }

    /* ⭐ 3. 运动模式在运行 */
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

    /* ⭐ 4. 手动模式（电机正在转），直接切换速度 */
    if (motor_is_running())
    {
        motor_set_speed_direct(actual_speed);
        motion_mode_set_current_speed(actual_speed);

        resp[0] = 0x01;
        resp[1] = 0x00;
        send_response(conn_handle, CMD_SET_SPEED, resp, sizeof(resp));
        ESP_LOGI(TAG, "Manual speed changed directly to: %s (%d)", speed_name, actual_speed);
        return;
    }

    /* ⭐ 5. 电机停止，只记录速度 */
    resp[0] = 0x01;
    resp[1] = 0x00;
    send_response(conn_handle, CMD_SET_SPEED, resp, sizeof(resp));
    ESP_LOGI(TAG, "Speed recorded (motor stopped): %s (%d)", speed_name, actual_speed);
}

/*==============================================================================
 * ⭐ TEST 模式命令处理
 *============================================================================*/

/**
 * @brief 处理 TEST 模式配置命令
 * @note 数据格式: data[0] = speed_low_byte, data[1] = speed_high_byte (可选)
 *       如果 len < 2，使用默认速度 TEST_AB_DEFAULT_SPEED
 */

static void handle_test_config(uint16_t conn_handle, uint8_t *data, uint8_t len)
{
    ESP_LOGI(TAG, "handle_test_config: len=%d", len);

    /* ⭐⭐⭐ 1. 无论电机处于什么状态，立即停止 */
    ESP_LOGW(TAG, "TEST config received, stopping all motion immediately...");

    if (test_ab_is_running())
    {
        test_ab_stop();
    }

    if (motion_mode_is_active())
    {
        motion_mode_stop();
    }

    motor_stop();

    /* ⭐ 清除配置（互斥） */
    test_ab_clear_config();
    motion_mode_clear_config();

    vTaskDelay(pdMS_TO_TICKS(200));

    ESP_LOGI(TAG, "All motion stopped, old config cleared");

    /* ⭐⭐⭐ 2. 解析新配置 */
    uint16_t speed = TEST_AB_DEFAULT_SPEED;

    if (len >= 2)
    {
        speed = (data[0] << 8) | data[1];
        ESP_LOGI(TAG, "Speed from data: %d", speed);
    }

    test_ab_configure(speed);
    test_mode_configured = true;

    uint8_t resp[3];
    resp[0] = 0x01;
    resp[1] = (speed >> 8) & 0xFF;
    resp[2] = speed & 0xFF;

    send_response(conn_handle, CMD_TEST_CONFIG, resp, sizeof(resp));
    ESP_LOGI(TAG, "TEST mode configured, speed=%d", speed);
}
/**
 * @brief 处理 TEST 模式启动命令
 */
static void handle_test_start(uint16_t conn_handle)
{
    uint8_t resp[2];

    if (!test_mode_configured)
    {
        resp[0] = 0x00;
        resp[1] = 0x01; // 错误：未配置
        send_response(conn_handle, CMD_TEST_START, resp, sizeof(resp));
        ESP_LOGW(TAG, "TEST start failed: not configured");
        return;
    }

    if (test_ab_is_running())
    {
        resp[0] = 0x00;
        resp[1] = 0x02; // 错误：已在运行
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

/**
 * @brief 处理 TEST 模式停止命令
 */
static void handle_test_stop(uint16_t conn_handle)
{
    test_ab_stop();
    motor_abort_ramp = false;

    uint8_t resp[1] = {0x01};
    send_response(conn_handle, CMD_TEST_STOP, resp, sizeof(resp));
    ESP_LOGI(TAG, "TEST stopped");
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

    // 3. ⭐ 校验 checksum（新增）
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
        ESP_LOGI(TAG, "CMD: MOTOR FORWARD");
        motor_smooth_switch(MOTOR_FORWARD, SPEED_HIGH, 2);
        motion_mode_set_current_speed(SPEED_HIGH);
        {
            uint8_t resp[] = {0x01};
            send_response(conn_handle, cmd, resp, sizeof(resp));
        }
        break;
    case CMD_MOTOR_BACKWARD:
        ESP_LOGI(TAG, "CMD: MOTOR BACKWARD");
        motor_smooth_switch(MOTOR_BACKWARD, SPEED_HIGH, 2);
        motion_mode_set_current_speed(SPEED_HIGH);
        {
            uint8_t resp[] = {0x01};
            send_response(conn_handle, cmd, resp, sizeof(resp));
        }
        break;
    case CMD_MOTOR_STOP:
        ESP_LOGI(TAG, "CMD: MOTOR STOP");
        motor_stop();
        {
            uint8_t resp[] = {0x01};
            send_response(conn_handle, cmd, resp, sizeof(resp));
        }
        break;
    case CMD_MOTOR_TEST_LOW:
        ESP_LOGI(TAG, "CMD: TEST LOW");
        motor_smooth_switch(MOTOR_FORWARD, SPEED_LOW, 2);
        motion_mode_set_current_speed(SPEED_LOW);
        {
            uint8_t resp[] = {0x01};
            send_response(conn_handle, cmd, resp, sizeof(resp));
        }
        break;
    case CMD_MOTOR_TEST_MID:
        ESP_LOGI(TAG, "CMD: TEST MID");
        motor_smooth_switch(MOTOR_FORWARD, SPEED_MID, 2);
        motion_mode_set_current_speed(SPEED_MID);
        {
            uint8_t resp[] = {0x01};
            send_response(conn_handle, cmd, resp, sizeof(resp));
        }
        break;
    case CMD_MOTOR_TEST_HIGH:
        ESP_LOGI(TAG, "CMD: TEST HIGH");
        motor_smooth_switch(MOTOR_FORWARD, SPEED_HIGH, 2);
        motion_mode_set_current_speed(SPEED_HIGH);
        {
            uint8_t resp[] = {0x01};
            send_response(conn_handle, cmd, resp, sizeof(resp));
        }
        break;

    /* ⭐ TEST 模式命令 */
    case CMD_TEST_CONFIG:
        handle_test_config(conn_handle, content, content_len);
        break;
    case CMD_TEST_START:
        motor_abort_ramp = false;
        handle_test_start(conn_handle);
        break;
    case CMD_TEST_STOP:
        handle_test_stop(conn_handle);
        motor_abort_ramp = false;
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