/**
 * @file middleware_gap.c
 * @brief BLE GAP服务实现文件
 * @author ESP32 Team
 */

#include "middleware_gap.h"
#include "common.h"
#include "middleware_gatt_svc.h"
#include "esp_mac.h"
#undef TAG
#define TAG "GAP"

// 私有函数声明
static inline void format_addr(char *addr_str, uint8_t addr[]);
static void print_conn_desc(struct ble_gap_conn_desc *desc);
static void start_advertising(void);
static int gap_event_handler(struct ble_gap_event *event, void *arg);

// 全局变量
/** 当前连接句柄 */
uint16_t current_conn_handle = BLE_HS_CONN_HANDLE_NONE;

// 静态变量
static uint8_t own_addr_type;
static uint8_t addr_val[6] = {0};
static uint8_t esp_uri[] = {
    BLE_GAP_URI_PREFIX_HTTPS, '/', '/', 'e', 's', 'p', 'r', 'e', 's', 's', 'i', 'f', '.', 'c', 'o', 'm'};

// 私有函数实现
/**
 * @brief 格式化蓝牙地址为字符串
 * @param addr_str 输出字符串缓冲区
 * @param addr 蓝牙地址数组
 */
static inline void format_addr(char *addr_str, uint8_t addr[])
{
    sprintf(addr_str, "%02X:%02X:%02X:%02X:%02X:%02X", addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);
}
/**
 * @brief 打印连接描述信息
 * @param desc 连接描述结构指针
 */
static void print_conn_desc(struct ble_gap_conn_desc *desc)
{
    char addr_str[18] = {0};

    ESP_LOGI(TAG, "connection handle: %d", desc->conn_handle);

    format_addr(addr_str, desc->our_id_addr.val);
    ESP_LOGI(TAG, "device id address: type=%d, value=%s", desc->our_id_addr.type, addr_str);

    format_addr(addr_str, desc->peer_id_addr.val);
    ESP_LOGI(TAG, "peer id address: type=%d, value=%s", desc->peer_id_addr.type, addr_str);

    ESP_LOGI(TAG,
             "conn_itvl=%d, conn_latency=%d, supervision_timeout=%d, "
             "encrypted=%d, authenticated=%d, bonded=%d\n",
             desc->conn_itvl, desc->conn_latency, desc->supervision_timeout, desc->sec_state.encrypted,
             desc->sec_state.authenticated, desc->sec_state.bonded);
}

/**
 * @brief 启动广播
 */
static void start_advertising(void)
{
    int rc = 0;
    const char *name;
    struct ble_hs_adv_fields adv_fields = {0};
    struct ble_hs_adv_fields rsp_fields = {0};
    struct ble_gap_adv_params adv_params = {0};

    adv_fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    name = ble_svc_gap_device_name();
    adv_fields.name = (uint8_t *)name;
    adv_fields.name_len = strlen(name);
    adv_fields.name_is_complete = 1;

    adv_fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;
    adv_fields.tx_pwr_lvl_is_present = 1;

    adv_fields.appearance = BLE_GAP_APPEARANCE_GENERIC_TAG;
    adv_fields.appearance_is_present = 1;

    adv_fields.le_role = BLE_GAP_LE_ROLE_PERIPHERAL;
    adv_fields.le_role_is_present = 1;

    rc = ble_gap_adv_set_fields(&adv_fields);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "failed to set advertising data, error code: %d", rc);
        return;
    }

    rsp_fields.device_addr = addr_val;
    rsp_fields.device_addr_type = own_addr_type;
    rsp_fields.device_addr_is_present = 1;

    rsp_fields.uri = esp_uri;
    rsp_fields.uri_len = sizeof(esp_uri);

    rsp_fields.adv_itvl = BLE_GAP_ADV_ITVL_MS(500);
    rsp_fields.adv_itvl_is_present = 1;

    rc = ble_gap_adv_rsp_set_fields(&rsp_fields);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "failed to set scan response data, error code: %d", rc);
        return;
    }

    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    adv_params.itvl_min = BLE_GAP_ADV_ITVL_MS(500);
    adv_params.itvl_max = BLE_GAP_ADV_ITVL_MS(510);

    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &adv_params, gap_event_handler, NULL);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "failed to start advertising, error code: %d", rc);
        return;
    }
    ESP_LOGI(TAG, "advertising started!");
}

/**
 * @brief GAP事件处理回调函数
 * @param event 事件指针
 * @param arg 用户参数
 * @return 0成功，错误码失败
 * @note NimBLE采用事件驱动模型，此函数在调用ble_gap_adv_start时注册
 */
static int gap_event_handler(struct ble_gap_event *event, void *arg)
{
    struct ble_gap_conn_desc desc;
    int rc = 0;

    switch (event->type)
    {

    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0)
        {
            ESP_LOGI(TAG, "Connected!");
            current_conn_handle = event->connect.conn_handle;
            rc = ble_gap_conn_find(event->connect.conn_handle, &desc);
            if (rc != 0)
            {
                ESP_LOGE(TAG, "failed to find connection by handle, error code: %d", rc);
                return rc;
            }
            print_conn_desc(&desc);

            struct ble_gap_upd_params params = {.itvl_min = 40,
                                                .itvl_max = 60,
                                                .latency = 0,
                                                .supervision_timeout = 30000,
                                                .min_ce_len = 0,
                                                .max_ce_len = 0};
            ble_gap_update_params(event->connect.conn_handle, &params);

            vTaskDelay(pdMS_TO_TICKS(200));
            send_motion_status(current_conn_handle, "Connected");
        }
        else
        {
            ESP_LOGI(TAG, "Connection failed, status=%d", event->connect.status);
            start_advertising();
        }
        return rc;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Device disconnected, reason=%d (0x%04X)", event->disconnect.reason, event->disconnect.reason);
        current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        start_advertising();
        return rc;

    case BLE_GAP_EVENT_CONN_UPDATE:
        ESP_LOGI(TAG, "Connection parameters updated, status=%d", event->conn_update.status);
        return rc;

    case BLE_GAP_EVENT_CONN_UPDATE_REQ:
        ESP_LOGI(TAG, "Received connection update request");
        return rc;

    case BLE_GAP_EVENT_SUBSCRIBE:
        return 0;

    default:
        return rc;
    }
}

/**
 * @brief 初始化广播
 */
void adv_init(void)
{
    int rc = 0;
    char addr_str[18] = {0};

    rc = ble_hs_util_ensure_addr(0);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "device does not have any available bt address!");
        return;
    }

    rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "failed to infer address type, error code: %d", rc);
        return;
    }

    rc = ble_hs_id_copy_addr(own_addr_type, addr_val, NULL);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "failed to copy device address, error code: %d", rc);
        return;
    }
    format_addr(addr_str, addr_val);
    ESP_LOGI(TAG, "device address: %s", addr_str);

    start_advertising();
}

/**
 * @brief 初始化GAP服务
 * @return 0成功，错误码失败
 */
int gap_init(void)
{
    int rc = 0;
    uint8_t own_addr[6];
    esp_read_mac(own_addr, ESP_MAC_BT);

    /* 2. 生成设备名 LENG + MAC 后两位 */
    char device_name[16];
    snprintf(device_name, sizeof(device_name), "LENG%02X%02X", own_addr[4], own_addr[5]);
    ESP_LOGI(TAG, "Device name: %s", device_name);
    ble_svc_gap_init();

    rc = ble_svc_gap_device_name_set(device_name);
    if (rc != 0)
    {
        ESP_LOGE(TAG, "failed to set device name to %s, error code: %d", device_name, rc);
        return rc;
    }
    return rc;
}