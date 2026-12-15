/**
 * @file hall_report.h
 * @brief 霍尔脉冲蓝牙上报（调试/验证用）
 *
 * 每 500ms 读取一次霍尔累计脉冲、方向、转速，
 * 通过 BLE 通知 0xFFF2 以 ASCII 文本发送，蓝牙调试助手可直接查看：
 *   HALL:1234 DIR:F RPM:12.3
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* 上报周期（毫秒） */
#define HALL_REPORT_PERIOD_MS 500

/**
 * @brief 启动霍尔脉冲上报任务
 * @note 必须在 sensor_init() 之后调用
 */
void hall_report_init(void);

#ifdef __cplusplus
}
#endif
