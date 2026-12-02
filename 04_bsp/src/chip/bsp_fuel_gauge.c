#include "bsp_fuel_gauge.h"

#include <string.h>

#include "bsp_bat_ip2366.h"

/* ============================================================================
 * 电量计适配层（fuel gauge abstraction）
 * ============================================================================
 *
 * 【存在意义】
 * 上层（02_service/bat）只认 bsp_fuel_gauge_status_t，不认具体芯片。
 * 换芯片（IP2366 → 其他 PMIC）时，只需在本文件把调用换成新芯片驱动，
 * 并在 bsp_fuel_gauge_init/read_status 里做字段映射，业务层零改动。
 *
 * 【与 I2C 的关系】
 * 本文件**不直接碰 I2C**：所有寄存器地址、时序窗口、低字节优先等协议细节
 * 都在 bsp_bat_ip2366.c（IP2366 专用驱动）里，总线时序在 05_hal/hal_i2c.c 里。
 * 这样分层好处是：换芯片不用动总线封装，换总线（I2C→SPI）不用动芯片驱动。
 *
 * 【错误处理约定】
 * 读失败时返回非 ESP_OK，并把输出结构体清零（保留 present 真实值），
 * 上层据此走「ADC 降级」路径，不会误用上一次的残值。
 * ========================================================================== */

esp_err_t bsp_fuel_gauge_init(void)
{
    return ip2366_init();
}

bool bsp_fuel_gauge_is_present(void)
{
    return ip2366_is_present();
}

esp_err_t bsp_fuel_gauge_read_status(bsp_fuel_gauge_status_t *st)
{
    if (st == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    ip2366_status_t ipst;
    esp_err_t ret = ip2366_read_status(&ipst);
    if (ret != ESP_OK) {
        memset(st, 0, sizeof(*st));
        st->present = ip2366_is_present();
        return ret;
    }

    memset(st, 0, sizeof(*st));
    st->valid = ipst.valid;
    st->present = ipst.present;
    st->vbat_mv = ipst.vbat_mv;
    st->ibat_ma = ipst.ibat_ma;
    st->vsys_mv = ipst.vsys_mv;
    st->isys_ma = ipst.isys_ma;
    st->vbus_mv = ipst.vbus_mv;
    st->chg_state = ipst.chg_state;
    st->charging = ipst.charging;
    st->full = ipst.full;
    st->discharging = ipst.discharging;
    st->vbus_ok = ipst.vbus_ok;
    st->vbus_ov = ipst.vbus_ov;
    st->fault_vsys_oc = ipst.fault_vsys_oc;
    st->fault_vsys_scd = ipst.fault_vsys_scd;
    st->fault = ipst.fault;
    st->ntc_mv = ipst.ntc_mv;
    st->temp_c = ipst.temp_c;
    st->temp_valid = ipst.temp_valid;
    return ESP_OK;
}

esp_err_t bsp_fuel_gauge_read_register(uint8_t reg, uint8_t *value)
{
    return ip2366_read_reg8(reg, value);
}
