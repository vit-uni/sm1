/**
 * @file gatt_svr.h
 * @brief BLE GATT服务头文件
 * @author ESP32 Team
 * @date 2024-2025
 */

#ifndef MIDDLEWARE_GATT_SVC_H
#define MIDDLEWARE_GATT_SVC_H

/*==============================================================================
 * NimBLE GATT API 头文件
 *============================================================================*/
#include "host/ble_gatt.h"
#include "services/gatt/ble_svc_gatt.h"

/*==============================================================================
 * NimBLE GAP API 头文件
 *============================================================================*/
#include "host/ble_gap.h"

/*==============================================================================
 * 外部变量声明
 *============================================================================*/

/** 当前连接句柄 */
extern uint16_t current_conn_handle;

/*==============================================================================
 * 公共函数声明
 *============================================================================*/

/**
 * @brief GATT服务注册回调函数
 * @param ctxt 注册上下文
 * @param arg 用户参数
 */
void gatt_svr_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg);

/**
 * @brief GATT服务订阅回调函数
 * @param event GAP事件指针
 */
void gatt_svr_subscribe_cb(struct ble_gap_event *event);

/**
 * @brief 初始化GATT服务
 * @return 0成功，错误码失败
 */
int gatt_svc_init(void);

/**
 * @brief 发送BLE通知
 * @param conn_hanlde 连接句柄
 * @param data 数据指针
 * @param len 数据长度
 */
void send_notification(uint16_t conn_hanlde, uint8_t *data, uint16_t len);

/**
 * @brief 发送运动状态通知（带限流）
 * @param conn_handle 连接句柄
 * @param status 状态字符串
 */
void send_motion_status(uint16_t conn_handle, const char *status);

/**
 * @brief 设置连接句柄
 * @param conn_handle 连接句柄
 */
void gatt_set_connection(uint16_t conn_handle);

/**
 * @brief 检查连接状态
 * @return true=已连接, false=未连接
 */
bool gatt_is_connected(void);

/**
 * @brief 智能心跳发送（自动控制频率）
 * @param conn_handle 连接句柄
 */
void send_smart_heartbeat(uint16_t conn_handle);

/**
 * @brief 发送进度状态（带限流）
 * @param conn_handle 连接句柄
 * @param loop_count 循环次数
 * @param progress 进度百分比
 */
void send_progress_status(uint16_t conn_handle, int loop_count, int progress);

#endif /* MIDDLEWARE_GATT_SVC_H */