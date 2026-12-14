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
/*
 * I2C 端口和 SCL/SDA 引脚统一在 05_hal/bsp_i2c.h 定义，避免 HAL 反向依赖 BSP。
 * IP2366 手册 I2C 地址：写 0xEA、读 0xEB；换算成 7 位地址为 0x75。
 */
#define IP2366_I2C_ADDR         0x75
#define IP2366_INT_GPIO         GPIO_NUM_4   /* TODO: 待硬件确认，I2C 型号 GPIO1 为 INT */
#define IP2366_INT_ACTIVE_LEVEL 1            /* 手册：唤醒后 INT 拉高，允许 I2C 通信 */

/*
 * NTC：IP2366 NTC 引脚参考 10K@25℃ B=3380。
 * 当前硬件未确认是否接 NTC，先关闭温度换算；未接 NTC 时 NTC 脚必须对地 10K。
 */
#define IP2366_HAS_NTC          0
#define IP2366_NTC_R25          10000.0f
#define IP2366_NTC_BETA         3380.0f

/* ---------- 其他 ---------- */
#define FAN_NTC_GPIO            GPIO_NUM_8   /* FAN NTC → GPIO8 → ADC1_CH7 */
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