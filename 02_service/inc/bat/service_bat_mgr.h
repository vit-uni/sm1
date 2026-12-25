#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 电池充放电保护状态机状态枚举（state_machine_step() 中按这些状态转移） */
typedef enum {
    BAT_ST_IDLE = 0,      /* 空闲态：无充电、无低电、无保护 */
    BAT_ST_CHARGING,      /* 充电中 */
    BAT_ST_FULL,          /* 充满 */
    BAT_ST_LOW_BATT,      /* 低电量 */
    BAT_ST_CRITICAL,      /* 临界低电 */
    BAT_ST_PROTECT_OV,    /* 过压保护 */
    BAT_ST_PROTECT_UV,    /* 欠压保护 */
    BAT_ST_PROTECT_TEMP,  /* 温度保护 */
    BAT_ST_PROTECT_OC,    /* 过流保护 */
    BAT_ST_FAULT_LATCH    /* 故障锁存：保护触发后锁存，条件解除才恢复 */
} bat_state_t;

/* BLE 上报结构（__attribute__((packed))：去掉字节对齐填充，按紧凑布局发 BLE） */
typedef struct __attribute__((packed)) {
    uint8_t  soc;         /* SOC 电量百分比（0~100） */
    uint16_t voltage_mv;  /* 电池电压，mV */
    int16_t  current_ma;  /* 电池总放电电流，mA，正=放电 */
    int8_t   temp_c;      /* 电池温度，℃ */
    uint8_t  chg_state;   /* 状态机状态（bat_state_t 枚举值，字段名沿用 chg_state） */
    uint8_t  fault_flags; /* 故障标志位：bit0=OV bit1=UV bit2=TEMP bit3=OC */
    uint16_t remain_min;  /* 剩余可用时间，分钟 */
} bat_status_payload_t;

/* 对外接口 */
esp_err_t   bat_mgr_init(void);
void        bat_mgr_task(void *arg);
bat_state_t bat_mgr_get_state(void);
int         bat_mgr_get_soc(void);
float       bat_mgr_get_voltage(void);
/* 电池总放电电流（电机 + 系统 + OTG），用于 SOC 积分与剩余时间估算 */
float       bat_mgr_get_current(void);
/* 电机支路电流（INA199 / GPIO1），电池总放电电流的三路之一 */
float       bat_mgr_get_motor_current(void);
/* 设置系统负载电流 I_SYS（模型估算，见 bsp_bat_hw.h 的 BAT_SYS_IDLE/ACTIVE_MA） */
void        bat_mgr_set_sys_current_ma(float ma);

/* SOC 模块 */
/* 电压 → SOC（分段线性插值，带小数） */
float       voltage_to_soc_f(float vpack);
/* 电压 → SOC（整数%，用于对外上报） */
int         voltage_to_soc(float vpack);
/* 库仑积分主入口：放电电流 + 充电电流（来自 IP2366）双路输入 */
void        coulomb_update_ext(float dischg_ma, float chg_ma, bool charging);
/* 兼容接口：只有一路电流时使用（充电态按充电电流解释） */
void        coulomb_update(float current_ma, bool charging);
float       bat_soc_get(void);
void        bat_soc_set(float s);

#ifdef __cplusplus
}
#endif
