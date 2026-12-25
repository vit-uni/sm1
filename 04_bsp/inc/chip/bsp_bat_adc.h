/**
 * @file bsp_bat_adc.h
 * @brief 电池 ADC 采集接口：电池电压 + 电机支路电流
 *
 * 硬件连接（按原理图确认）：
 *   - 电池电压 V_BAT → GPIO2 → ADC1_CH1
 *   - 电机电流 VOUT  → GPIO1 → ADC1_CH0（INA199A1 输出）
 *
 * 【注意】GPIO1 测的是 VBAT_N → R11(10mΩ) → V_MOTOR 这条电机支路的电流，
 * 不含主控 / 屏幕 / LDO 的负载。
 * 该通道用于堵转判定、负载自适应、电机过流；
 * 同时它是电池总放电电流的三路之一（I_motor），与 IBAT、I_SYS 一起进入 SOC。
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "hal/adc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==============================================================================
 * 初始化
 *============================================================================*/

/**
 * @brief 初始化电池 ADC（同时配置电压通道和电流通道）
 */
void bat_adc_init(void);

/**
 * @brief INA199 零点标定
 *
 * 采集 CUR 通道若干次取均值作为零点 V_offset，之后所有电流读数都先扣掉它。
 *
 * 前置条件（调用方必须保证）：
 *   - 电机已停、无其他放电负载 —— 否则会把负载电流当成零点；
 *   - 未在充电 —— 充电时 INA199 输出被负向钳位在 0V，标定结果会偏低。
 *
 * 建议在 bat_mgr_init() 中、确认 Vbus 无电且未充电后调用一次。
 *
 * @return ESP_OK 成功；ESP_ERR_INVALID_STATE ADC 未初始化；ESP_FAIL 采样失败
 */
esp_err_t bat_adc_calibrate_zero(void);

/**
 * @brief 查询零点是否已完成标定
 * @return true=已标定（电流读数已扣零点）；false=未标定（零点按 0 处理）
 */
bool bat_adc_zero_calibrated(void);

/*==============================================================================
 * 电压读取
 *============================================================================*/

/**
 * @brief 读电池组实际电压
 * @return 电池组电压，单位伏特（已乘分压比）
 */
float bat_adc_get_voltage(void);

/**
 * @brief 读电池电压 ADC 引脚上的原始电压（未乘分压比）
 * @return ADC 引脚电压，单位伏特
 */
float bat_adc_get_voltage_raw(void);

/*==============================================================================
 * 电流读取
 *============================================================================*/

/**
 * @brief 读电机支路电流（已扣 INA199 零点）
 * @return 电流值，单位安培，正数表示流向电机
 * @note  电池总放电电流的三路之一（I_motor）；总电流请用 bat_mgr_get_current()
 */
float bat_adc_get_current_a(void);

/**
 * @brief 读电机支路电流（已扣 INA199 零点）
 * @return 电流值，单位毫安，正数表示流向电机
 */
float bat_adc_get_current_ma(void);

/*==============================================================================
 * 负载检测
 *============================================================================*/

/**
 * @brief 判断是否有负载（电流超过阈值）
 * @return true=有负载，false=无负载
 */
bool bat_adc_is_load_detected(void);

/*==============================================================================
 * 原始值读取（调试用）
 *============================================================================*/

/**
 * @brief 读电池电压通道的原始 ADC 值
 * @return 原始值 0~4095
 */
int bat_adc_get_voltage_raw_val(void);

/**
 * @brief 读电流通道的原始 ADC 值
 * @return 原始值 0~4095
 */
int bat_adc_get_current_raw_val(void);

/*==============================================================================
 * 通用通道（供 NTC 等其它模拟量复用同一个 ADC1 单元）
 *============================================================================*/

/**
 * @brief 在已创建的 ADC1 单元上追加配置一个通道
 * @param ch ADC 通道（如 ADC_CHANNEL_6）
 * @note 必须在 bat_adc_init() 之后调用
 */
void bat_adc_config_channel(adc_channel_t ch);

/**
 * @brief 读任意已配置通道的电压（带 8 次平均 + 校准）
 * @param ch ADC 通道
 * @return 引脚电压，单位伏特；未初始化或读取失败返回 0
 */
float bat_adc_read_voltage(adc_channel_t ch);

#ifdef __cplusplus
}
#endif