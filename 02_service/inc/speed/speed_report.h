/**
 * @file speed_report.h
 * @brief 电机转速蓝牙上报（调试/验证用）
 *
 * 每 1s 读取一次 GPIO43 的转速脉冲增量，换算 PPS / RPM，
 * 通过 BLE 通知 0xFFF2 以 ASCII 文本发送，蓝牙调试助手可直接查看：
 *   SPD:PPS:123 RPM:7380.0 CNT:4567
 * （CNT 为累计脉冲数，便于确认中断是否采到脉冲）
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* 上报周期（毫秒） */
#define SPEED_REPORT_PERIOD_MS 1000

/**
 * @brief 启动转速上报任务
 * @note 必须在 motor_speed_sensor_init() 之后调用
 */
void speed_report_init(void);

#ifdef __cplusplus
}
#endif
