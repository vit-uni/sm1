#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * IP2366 状态结构。
 *
 * 原始字段（vbat_mv / ibat_ma / chg_state / fault）保留给调试和旧代码；
 * 新代码应优先使用 charging / full / discharging / vbus_ok 等语义字段。
 */
typedef struct {
    bool     valid;
    bool     present;

    uint16_t vbat_mv;        /* 电池端电压，mV */
    int16_t  ibat_ma;        /* 电池端电流，mA，按有符号处理 */
    uint16_t vsys_mv;        /* 系统端电压，mV */
    int16_t  isys_ma;        /* 系统端电流，mA */
    uint16_t vbus_mv;        /* 由 Chg_Vbus 档位换算的输入电压，mV */

    uint8_t  chg_state;      /* 0=待机 1=涓流 2=恒流 3=恒压 4=等待 5=充满 6=超时 */
    uint8_t  chg_vbus_code;  /* 0x33[2:0] 输入电压档位原始码 */
    bool     chg_en;         /* 0x31[5] 充电标志 */
    bool     chg_end;        /* 0x31[4] 充满标志 */
    bool     output_en;      /* 0x31[3] 放电输出已打开 */
    bool     charging;       /* 语义：正在充电（含涓流/恒流/恒压/等待） */
    bool     full;           /* 语义：已充满 */
    bool     discharging;    /* 语义：放电输出已打开且不在充电 */

    bool     vbus_ok;        /* 0x33[7] Vbus 有电 */
    bool     vbus_ov;        /* 0x33[6] Vbus 过压 */

    bool     sink_ok;        /* 0x34[7] Type-C Sink 连接 */
    bool     src_ok;         /* 0x34[6] Type-C Src 连接 */
    bool     sink_pd_ok;     /* 0x34[4] Sink PD 连接 */
    bool     src_pd_ok;      /* 0x34[5] Src PD 连接 */

    bool     fault_vsys_oc;  /* 0x38[5] Vsys 输出过流 */
    bool     fault_vsys_scd; /* 0x38[4] Vsys 输出短路 */
    uint8_t  fault;          /* 0x38 原始值 */

    uint16_t ntc_mv;         /* 0x78/0x79 NTC 引脚电压，mV */
    int16_t  temp_c;         /* 由 NTC 换算的温度，℃；temp_valid=false 时无效 */
    bool     temp_valid;
} ip2366_status_t;

/**
 * @brief 初始化 I2C 总线并探测 IP2366（可重复调用，掉电/复位后可重试）
 *
 * 内部顺序：总线初始化 → INT 引脚配置 → 等待 INT 就绪（手册 100ms 窗口）→ probe。
 * INT 等待超时只告警仍继续 probe，兼容未接 INT 的样机。
 */
esp_err_t ip2366_init(void);

/**
 * @brief IP2366 是否在线
 */
bool ip2366_is_present(void);

/**
 * @brief 读一次完整状态（VBAT/IBAT/VSYS/ISYS/充电状态/故障/NTC）
 *
 * 读取顺序遵循手册：同一物理量的低 8 位寄存器必须先读，再读高 8 位。
 */
esp_err_t ip2366_read_status(ip2366_status_t *st);

/**
 * @brief 读单个 8 位寄存器（调试/诊断用）
 *
 * @note 若 INT 已配置且当前为“必须停止访问”的低电平，直接返回 ESP_ERR_INVALID_STATE，
 *       不发起事务（手册要求 INT 变低后 16ms 内停止访问 I2C）。
 */
esp_err_t ip2366_read_reg8(uint8_t reg, uint8_t *value);

/**
 * @brief 初始化 IP2366 INT 引脚（输入，用于判断是否允许 I2C 通信）
 */
esp_err_t ip2366_int_init(void);

/**
 * @brief 读取 INT 电平；true 表示手册定义的“允许 I2C 通信”状态
 */
bool ip2366_int_ready(void);

#ifdef __cplusplus
}
#endif
