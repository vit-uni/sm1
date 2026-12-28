/**
 * @file middleware_gatt_svc.h
 * @brief BLE GATT 服务头文件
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

#endif /* MIDDLEWARE_GATT_SVC_H */