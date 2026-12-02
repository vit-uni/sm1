#ifndef BSP_FUEL_GAUGE_H
#define BSP_FUEL_GAUGE_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 电量计/电池管理芯片设备抽象（04_bsp）。
 *
 * 02_service 只依赖本头文件，不直接 include 具体芯片寄存器头。
 * 具体芯片（当前为 IP2366）在 bsp_fuel_gauge.c 中适配。
 *
 * 注意：IP2366 的 I2C 不提供电池剩余电量（SOC）百分比，
 * SOC 必须由 02_service/battery_service 根据电压/电流计算。
 */
typedef struct {
    bool     valid;
    bool     present;

    uint16_t vbat_mv;        /* 电池端电压，mV */
    int16_t  ibat_ma;        /* 电池端电流，mA，正负方向由芯片定义 */
    uint16_t vsys_mv;        /* 系统端电压，mV */
    int16_t  isys_ma;        /* 系统端电流，mA */
    uint16_t vbus_mv;        /* 输入电压，mV */

    uint8_t  chg_state;      /* 原始充电状态：0=待机 1=涓流 2=恒流 3=恒压 4=等待 5=充满 6=超时 */
    bool     charging;       /* 正在充电（含涓流/恒流/恒压/等待） */
    bool     full;           /* 已充满 */
    bool     discharging;    /* 放电输出已打开且不在充电 */
    bool     vbus_ok;        /* 输入 Vbus 有电 */
    bool     vbus_ov;        /* 输入 Vbus 过压 */

    bool     fault_vsys_oc;  /* Vsys 输出过流 */
    bool     fault_vsys_scd; /* Vsys 输出短路 */
    uint8_t  fault;          /* 故障寄存器原始值 */

    uint16_t ntc_mv;         /* NTC 引脚电压，mV */
    int16_t  temp_c;         /* 温度，℃；temp_valid=false 时无效 */
    bool     temp_valid;
} bsp_fuel_gauge_status_t;

/**
 * @brief 初始化电量计设备（内部会初始化 I2C 并探测芯片）
 */
esp_err_t bsp_fuel_gauge_init(void);

/**
 * @brief 电量计芯片是否在线
 */
bool bsp_fuel_gauge_is_present(void);

/**
 * @brief 读取一次完整电池状态
 */
esp_err_t bsp_fuel_gauge_read_status(bsp_fuel_gauge_status_t *st);

/**
 * @brief 读芯片单个寄存器（调试/诊断用）
 */
esp_err_t bsp_fuel_gauge_read_register(uint8_t reg, uint8_t *value);

#ifdef __cplusplus
}
#endif

#endif /* BSP_FUEL_GAUGE_H */
