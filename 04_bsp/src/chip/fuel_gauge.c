#include "fuel_gauge.h"

#include <string.h>

#include "bat_ip2366.h"

esp_err_t fuel_gauge_init(void)
{
    return ip2366_init();
}

bool fuel_gauge_is_present(void)
{
    return ip2366_is_present();
}

esp_err_t fuel_gauge_read_status(fuel_gauge_status_t *st)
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

esp_err_t fuel_gauge_read_register(uint8_t reg, uint8_t *value)
{
    return ip2366_read_reg8(reg, value);
}
