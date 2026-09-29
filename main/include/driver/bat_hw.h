#pragma once
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
/* ============================================================
 * 电池管理硬件配置
 * IO 已从原理图确认
 * ============================================================ */

/* ---------- ADC ---------- */
#define BAT_ADC_UNIT            ADC_UNIT_1
#define BAT_VOLT_GPIO           GPIO_NUM_2      /* GPIO2 → ADC1_CH1 */
#define BAT_VOLT_CHANNEL        ADC_CHANNEL_1
#define CUR_ADC_GPIO            GPIO_NUM_1      /* GPIO1 → ADC1_CH0 */
#define CUR_ADC_CHANNEL         ADC_CHANNEL_0

/* 分压比：(R66 + R68) / R68 ≈ 21.5
 * TODO: PCB 回来后万用表实测反推 */
#define BAT_VOLT_DIV_RATIO      21.5f

/* ---------- INA199 ---------- */
#define INA199_GAIN             50.0f
#define SHUNT_RESISTOR          0.01f
#define INA199_REF_MODE         0       /* 0=REF接GND，只能测放电 */

/* ---------- I2C / IP2366 ---------- */
#define I2C_MASTER_NUM          I2C_NUM_0
#define I2C_MASTER_SCL_IO       GPIO_NUM_41
#define I2C_MASTER_SDA_IO       GPIO_NUM_42
#define I2C_MASTER_FREQ_HZ      100000
#define IP2366_I2C_ADDR         0x75    /* TODO: 扫描确认 */

/* ---------- 其他 ---------- */
#define FAN_NTC_GPIO            GPIO_NUM_7
/* ---------- 电池参数（6S） ---------- */
#define BAT_CELLS               6
#define BAT_CAPACITY_MAH        2500.0f

#define VBAT_OV_LIMIT           25.5f
#define VBAT_UV_LIMIT           18.0f
#define VBAT_FULL               25.2f
#define VBAT_RECHARGE           24.6f
#define VBAT_OCV_CAL_MIN        19.0f
#define VBAT_OCV_CAL_MAX        25.0f

#define SOC_LOW                 20
#define SOC_CRITICAL            10
#define SOC_LOW_RECOVER         25
#define SOC_CRITICAL_RECOVER    15

#define TEMP_CHG_MIN            0.0f
#define TEMP_CHG_MAX            45.0f
#define TEMP_DISCHG_MIN         -20.0f
#define TEMP_DISCHG_MAX         60.0f

#define OVER_CURRENT_MA         5000.0f
#define CHG_DONE_CURRENT_MA     100.0f