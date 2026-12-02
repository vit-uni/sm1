/**
 * @file gap_svc.h
 * @brief BLE GAP服务头文件
 * @author ESP32 Team
 * @date 2024-2025
 */

#ifndef MIDDLEWARE_GAP_H
#define MIDDLEWARE_GAP_H

/*==============================================================================
 * NimBLE GAP API 头文件
 *============================================================================*/
#include "host/ble_gap.h"
#include "services/gap/ble_svc_gap.h"

/*==============================================================================
 * 宏定义
 *============================================================================*/

/** 通用标签外观值 */
#define BLE_GAP_APPEARANCE_GENERIC_TAG 0x0200

/** HTTPS URI前缀 */
#define BLE_GAP_URI_PREFIX_HTTPS 0x17

/** 外设角色 */
#define BLE_GAP_LE_ROLE_PERIPHERAL 0x00

/*==============================================================================
 * 公共函数声明
 *============================================================================*/

/**
 * @brief 初始化广播
 */
void adv_init(void);

/**
 * @brief 初始化GAP服务
 * @return 0成功，错误码失败
 */
int gap_init(void);

#endif /* MIDDLEWARE_GAP_H */