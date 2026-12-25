#pragma once
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
/* ============================================================
 * 电池管理硬件配置
 * IO 已从原理图确认
 * ============================================================ */

/* ---------- ADC ---------- */
/*
 * ADC 单元：电池电压用 ADC2、电机电流用 ADC1（两者分属不同单元，需分别建句柄）。
 *   - 电池电压：GPIO14 = ADC2_CH3
 *   - 电机电流：GPIO1  = ADC1_CH0
 */
#define BAT_VOLT_ADC_UNIT       ADC_UNIT_2      /* 电池电压采样用 ADC2 */
#define CUR_ADC_UNIT            ADC_UNIT_1      /* 电机电流采样用 ADC1 */

/*
 * 电池电压采样通道（ADC2_CH3，对应 GPIO14）：
 *   采「电池组电压」—— VBAT_N 经 R66(300K)/R68(39K) 分压后得到 V_BAT，
 *   满压 24.9V 时约 2.86V 送到本通道。原始读数经 bat_adc_get_voltage()
 *   乘分压比 BAT_VOLT_DIV_RATIO(8.692) 还原成真实电池电压。
 */
#define BAT_VOLT_GPIO           GPIO_NUM_14     /* GPIO14 → ADC2_CH3 */
#define BAT_VOLT_CHANNEL        ADC_CHANNEL_3

/*
 * 电机电流采样通道（ADC1_CH0，对应 GPIO1）：
 *   采「电机支路电流」—— R11(10mΩ) 串在 VBAT_N 与 V_MOTOR 之间，经 INA199A1
 *   开尔文取样（增益 50）后输出 VOUT = I × 0.01Ω × 50 = I × 0.5，送到本通道。
 *   原始读数经 bat_adc_get_current_a() 扣零点、除以 (SHUNT_RESISTOR × INA199_GAIN)
 *   还原成电机电流（安培）。
 */
#define CUR_ADC_GPIO            GPIO_NUM_1      /* GPIO1 → ADC1_CH0 */
#define CUR_ADC_CHANNEL         ADC_CHANNEL_0

/*
 * 分压比：(R66 + R68) / R68
 *
 * 依据原理图 ESP32-S3_V13.pdf：R66 = 300K，R68 = 39K，
 *   (300 + 39) / 39 = 8.692，与《2.1、电池管理数据采样分析》一致。
 *
 * 校验：24.9V × 39/339 = 2.86V，落在 ATTN12（约 3.1V）量程内，D11(3.3V)
 * 稳压管工作在拐点附近仅作钳位保护，不参与分压。上板后建议用万用表复核一次。
 */
#define BAT_VOLT_DIV_RATIO      8.692f

/* ---------- INA199 ---------- */
#define INA199_GAIN             50.0f
#define SHUNT_RESISTOR          0.01f
#define INA199_REF_MODE         0       /* 0=REF接GND，只能测放电 */

/* ---------- I2C / IP2366 ---------- */
/*
 * I2C 端口和 SCL/SDA 引脚统一在 05_hal/hal_i2c.h 定义，避免 HAL 反向依赖 BSP。
 * IP2366 手册 I2C 地址：写 0xEA、读 0xEB；换算成 7 位地址为 0x75。
 * 0xEA = 1110 1010  →  右移 1 位 = 0111 0101 = 0x75（写）
 * 0xEB = 1110 1011  →  右移 1 位 = 0111 0101 = 0x75（读）
 * 即通过0x75移位就能指定对应功能：从机地址，读写方向
 */
#define IP2366_I2C_ADDR         0x75
#define IP2366_INT_GPIO         GPIO_NUM_33  /* IP2366 INT 唤醒引脚，接 ESP32 GPIO33(Pin38) */
#define IP2366_INT_ACTIVE_LEVEL 1            /* 手册：唤醒后 INT 拉高，允许 I2C 通信 */
#define IP2366_EN_GPIO          GPIO_NUM_21  /* IP2366 EN 唤醒引脚(IP_KEY)，接 ESP32 GPIO21(Pin27) */
#define IP2366_EN_PULSE_MS      300          /* EN 唤醒脉冲时长：>100ms(短按下限) 且 <<10s(复位线) */

/*
 * NTC：IP2366 NTC 引脚参考 10K@25℃ B=3380。
 * 当前硬件未确认是否接 NTC，先关闭温度换算；未接 NTC 时 NTC 脚必须对地 10K。
 */
#define IP2366_HAS_NTC          0
#define IP2366_NTC_R25          10000.0f
#define IP2366_NTC_BETA         3380.0f

/* ---------- 其他 ---------- */
#define FAN_NTC_GPIO            GPIO_NUM_8   /* FAN NTC → GPIO8 → ADC1_CH7 */

/*
 * 系统负载电流 I_SYS 模型（见《2.5.1、电流走向和SOC电流积分分析》第 5 章）。
 *
 * 系统负载（MCU + 屏 + 蜂鸣器）没有功率采样点，只能估算。
 *
 * 【暂定】当前直接用常量 BAT_SYS_IDLE_MA = 10mA 代入，不再按屏亮/屏灭分档，
 * 由每天满充归 100% / 静置 OCV 校准把累积误差一次性归零兜底。
 * TODO：10mA 为暂定常量，待实测系统电流（屏关/屏亮/蜂鸣器各工况）后回填；
 *       若实测屏亮工况偏差明显，再启用 BAT_SYS_ACTIVE_MA 分档
 *       （经 bat_mgr_set_sys_current_ma() 由上层更新）。
 *
 * 这是电池总电流的第三路，与 IBAT、电机电流一起进入库仑积分。
 */
#define BAT_SYS_IDLE_MA         10.0f
#define BAT_SYS_ACTIVE_MA       50.0f

/* ---------- INA199 零点标定的运行时条件 ---------- */
/* 电机停转判据：转速低于该值认为电机未运行 */
#define BAT_ZERO_CAL_MAX_RPM    5.0f
/* 电机支路电流判据：读数超过该值认为仍有负载，本次不标定 */
#define BAT_ZERO_CAL_MAX_A      0.08f
/* ---------- 电池参数（6S） ---------- */
#define BAT_CELLS               6

/*
 * 单节充满电压（mV），取电池标签「Limited Charging Voltage = 24.9V」，
 * 即 6 串 × 4.15V/节 = 24.9V。
 *
 * IP2366 上电默认充满电压由 VSET 引脚外接电阻决定（规格书 §11.6 只有
 * 4.1V/4.2V/4.35V/4.4V 档，没有 4.15V），因此上电后由软件用 I2C 把
 * Vset 寄存器(0x02) 写成 4.15V 覆盖之，见 bsp_bat_ip2366.c 的
 * ip2366_configure_charge_voltage()。
 *
 * 寄存器换算公式（IP2366_I2C.pdf V1.14）：Vset = N*10mV + 2500mV（最高 4.4V）
 *   N = (4150 - 2500) / 10 = 165 = 0xA5
 */
#define BAT_CELL_FULL_MV        4150    /* 单节充满电压，mV，对应 4.15V/节 */
#define IP2366_VSET_CODE        165     /* Vset 寄存器值 N，对应 4.15V/节 */

/*
 * 额定容量 Qn，库仑积分的分母，直接线性决定 SOC 变化斜率。
 * 取 2295mAh 与电池标签额定容量（Rated Capacity 2295mAh）对齐，
 * 即标签额定能量换算 49.572Wh / 21.6V = 2.295Ah。
 * 原实现为 2500mAh（标签标称容量 2550mAh 的近似），两者差约 11%，
 * 会让放电时 SOC 下降偏慢；标签标称容量 2550mAh 为典型值，不用于积分。
 * 待整包恒流放电实测（记录 mA 与时间到截止电压）后择优定版。
 */
#define BAT_CAPACITY_MAH        2295.0f

/* ---------- SOC 估算参数 ---------- */
/* 充电库仑效率 η_ch：锂电 97%~99%，取中值 0.98 */
#define BAT_CHG_EFFICIENCY      0.98f
/* 静置判定门限：充/放电电流都小于该值，端电压才近似等于 OCV，可做电压校准 */
#define SOC_OCV_IDLE_MA         50.0f
/* 静置校准融合系数：每个采样周期把积分值向 OCV 值靠拢的比例，取小值避免跳变 */
#define SOC_OCV_BLEND           0.02f
/* 单次积分允许的最大时间片。任务被长时间挂起（OTA、整屏刷新）后不补积分 */
#define SOC_MAX_DT_S            5.0f

#define VBAT_OV_LIMIT           25.5f   /* 过压保护上限，高于充满电压，仅作安全网 */
#define VBAT_UV_LIMIT           18.0f   /* 欠压保护下限（3.0V/节） */
#define VBAT_FULL               (BAT_CELL_FULL_MV * BAT_CELLS / 1000.0f)  /* 充满电压 = 24.9V（4.15V/节） */
#define VBAT_RECHARGE           24.6f   /* 再充电回差：24.9V - 0.3V */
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