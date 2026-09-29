#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/bat_adc.h"
#include "driver/bat_ip2366.h"
#include "driver/bat_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 状态枚举 */
typedef enum {
    BAT_ST_IDLE = 0,
    BAT_ST_CHARGING,
    BAT_ST_FULL,
    BAT_ST_LOW_BATT,
    BAT_ST_CRITICAL,
    BAT_ST_PROTECT_OV,
    BAT_ST_PROTECT_UV,
    BAT_ST_PROTECT_TEMP,
    BAT_ST_PROTECT_OC,
    BAT_ST_FAULT_LATCH
} bat_state_t;

/* BLE 上报结构 */
typedef struct __attribute__((packed)) {
    uint8_t  soc;
    uint16_t voltage_mv;
    int16_t  current_ma;
    int8_t   temp_c;
    uint8_t  chg_state;
    uint8_t  fault_flags;
    uint16_t remain_min;
} bat_status_payload_t;

/* 对外接口 */
esp_err_t   bat_mgr_init(void);
void        bat_mgr_task(void *arg);
bat_state_t bat_mgr_get_state(void);
int         bat_mgr_get_soc(void);
float       bat_mgr_get_voltage(void);
float       bat_mgr_get_current(void);

/* SOC 模块 */
int         voltage_to_soc(float vpack);
void        coulomb_update(float current_ma, bool charging);
float       bat_soc_get(void);
void        bat_soc_set(float s);

#ifdef __cplusplus
}
#endif