#include "service_bat_mgr.h"
#include <math.h>
#include "esp_timer.h"
#include "bsp_bat_adc.h"
#include "bsp_bat_hw.h"

static float s_soc = 100.0f;
static int64_t s_last_us = 0;

/**
 * @brief 电压转电量（6S 锂电分段）
 */
int voltage_to_soc(float vpack)
{
    if (vpack >= 25.00f) return 100;
    if (vpack >= 24.60f) return 90;
    if (vpack >= 24.00f) return 80;
    if (vpack >= 23.40f) return 70;
    if (vpack >= 22.80f) return 60;
    if (vpack >= 22.20f) return 50;
    if (vpack >= 21.60f) return 40;
    if (vpack >= 21.00f) return 30;
    if (vpack >= 20.40f) return 20;
    if (vpack >= 19.80f) return 10;
    if (vpack >= 19.20f) return 5;
    return 0;
}

/**
 * @brief 库仑积分
 */
void coulomb_update(float current_ma, bool charging)
{
    int64_t now = esp_timer_get_time();
    if (s_last_us == 0) { s_last_us = now; return; }

    float dt_s = (now - s_last_us) / 1000000.0f;
    s_last_us = now;

    if (!charging) {
        float delta_mah = current_ma * dt_s / 3600.0f;
        s_soc -= (delta_mah / BAT_CAPACITY_MAH) * 100.0f;
    } else {
        float v = bat_adc_get_voltage();
        float ocv_soc = (float)voltage_to_soc(v);
        s_soc = s_soc * 0.98f + ocv_soc * 0.02f;
    }

    if (s_soc > 100.0f) s_soc = 100.0f;
    if (s_soc < 0.0f)   s_soc = 0.0f;
}

float bat_soc_get(void) { return s_soc; }
void  bat_soc_set(float s) { s_soc = s; }