/**
 * @file fan_ntc.h
 * @brief 风扇 NTC 温度传感器（50K B=3950，10K 上拉）
 *
 * 硬件连接（原理图）：
 *   +3.3V ── R60 10K ──┬── FAN NTC 节点 → GPIO8 → ADC1_CH7
 *                      │
 *                    C53 0.1uF
 *                      │
 *                     GND
 *   FAN NTC 节点 ── NTC(50K@25℃, B=3950) ── GND
 *
 * 分压关系：V_adc = 3.3 * R_ntc / (10K + R_ntc)
 *   25℃ → 50K → 2.75V
 *   温度升高 → R_ntc 减小 → V_adc 降低
 */

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

/*==============================================================================
 * 硬件参数（按实际物料修改）
 *============================================================================*/
#define FAN_NTC_ADC_GPIO 8          /* GPIO8 → ADC1_CH7，与 bat_hw.h 的 FAN_NTC_GPIO 一致 */
#define FAN_NTC_R_PULL 10000.0f     /* R60 上拉电阻 10K */
#define FAN_NTC_R25 50000.0f        /* NTC 25℃ 标称阻值 50K */
#define FAN_NTC_BETA 3950.0f        /* B 值 3950 */
#define FAN_NTC_VCC 3.3f            /* 上拉电源 */
#define FAN_NTC_REPORT_MS 30000     /* 蓝牙上报周期 5s */

/*==============================================================================
 * 接口
 *============================================================================*/

/**
 * @brief 初始化 NTC 通道并启动 5s 上报任务
 * @note 必须在 bat_adc_init() 之后调用
 */
void fan_ntc_init(void);

/**
 * @brief 读一次温度
 * @return 摄氏度；读数无效时返回 NAN
 */
float fan_ntc_get_celsius(void);

/**
 * @brief 读一次 NTC 阻值
 * @return 欧姆；读数无效时返回 -1
 */
float fan_ntc_get_resistance(void);

/**
 * @brief 最近一次温度是否有效
 */
bool fan_ntc_read_ok(void);

#ifdef __cplusplus
}
#endif
