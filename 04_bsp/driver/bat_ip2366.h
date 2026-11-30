#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* IP2366 状态结构 */
typedef struct {
    bool     valid;
    uint16_t vbat_mv;
    int16_t  ibat_ma;
    int16_t  temp_c;
    uint8_t  chg_state;     /* 0=待机 1=充电中 2=充满 3=故障 */
    uint8_t  fault;
} ip2366_status_t;

/* 初始化 I2C 并检测 IP2366 */
esp_err_t ip2366_init(void);

/* IP2366 是否存在 */
bool ip2366_is_present(void);

/* 读 IP2366 状态 */
esp_err_t ip2366_read_status(ip2366_status_t *st);