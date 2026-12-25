/**
 * @file fan_ntc.c
 * @brief 风扇 NTC 温度采集 + 5s 蓝牙上报
 *
 * 电路：3.3V — R60 10K — FAN NTC 节点(→GPIO8/ADC1_CH7) — NTC 50K — GND
 * 换算：
 *   R_ntc = R_pull * V_adc / (VCC - V_adc)
 *   1/T   = 1/T0 + (1/B) * ln(R_ntc / R25)
 *   T(℃)  = 1/(1/T) - 273.15
 */

#include "fan_ntc.h"

#include "bsp_bat_adc.h"
#include "common.h"
#include "middleware_gatt_svc.h"

#include "esp_log.h"
#include <math.h>

#undef TAG
#define TAG "FAN_NTC"

/* GPIO8 → ADC1_CH7 */
#define FAN_NTC_ADC_CHANNEL ADC_CHANNEL_7

/* 25℃ 对应的绝对温度 */
#define FAN_NTC_T0_K (273.15f + 25.0f)

static float s_last_celsius = NAN;

/*==============================================================================
 * 采集与换算
 *============================================================================*/

float fan_ntc_get_resistance(void)
{
    float v = bat_adc_read_voltage(FAN_NTC_ADC_CHANNEL);

    /* 电压贴边说明 NTC 开路/短路或超出分压范围，判为无效 */
    if (v <= 0.01f || v >= (FAN_NTC_VCC - 0.01f))
        return -1.0f;

    return FAN_NTC_R_PULL * v / (FAN_NTC_VCC - v);
}

float fan_ntc_get_celsius(void)
{
    float r = fan_ntc_get_resistance();
    if (r <= 0.0f)
    {
        s_last_celsius = NAN;
        return NAN;
    }

    float inv_t = (1.0f / FAN_NTC_T0_K) + (logf(r / FAN_NTC_R25) / FAN_NTC_BETA);
    if (inv_t <= 0.0f)
    {
        s_last_celsius = NAN;
        return NAN;
    }

    s_last_celsius = (1.0f / inv_t) - 273.15f;
    return s_last_celsius;
}

bool fan_ntc_read_ok(void)
{
    return isfinite(s_last_celsius);
}

/*==============================================================================
 * 5s 上报任务：ASCII 文本走 0xFFF2 通知，蓝牙调试助手可直接显示
 *============================================================================*/
static void fan_ntc_report_task(void *arg)
{
    (void)arg;

    while (1)
    {
        float t = fan_ntc_get_celsius();

        if (isfinite(t))
        {
            char msg[24];
            int n = snprintf(msg, sizeof(msg), "TEMP:%.1fC", t);

            send_notification(current_conn_handle, (uint8_t *)msg, (uint16_t)n);
            ESP_LOGI(TAG, "TEMP = %.1f C (R=%.0f ohm)", t, fan_ntc_get_resistance());
        }
        else
        {
            ESP_LOGW(TAG, "NTC invalid: check wiring / R60 / NTC");
        }

        vTaskDelay(pdMS_TO_TICKS(FAN_NTC_REPORT_MS));
    }
}

/*==============================================================================
 * 初始化
 *============================================================================*/
void fan_ntc_init(void)
{
    /* 复用 bat_adc 已创建的 ADC1 单元，避免重复 adc_oneshot_new_unit 冲突 */
    bat_adc_config_channel(FAN_NTC_ADC_CHANNEL);

    float t = fan_ntc_get_celsius();
    if (isfinite(t))
        ESP_LOGI(TAG, "init ok, %.1f C (R=%.0f ohm)", t, fan_ntc_get_resistance());
    else
        ESP_LOGW(TAG, "init read invalid, check FAN NTC wiring");

    xTaskCreate(fan_ntc_report_task, "fan_ntc", 3072, NULL, 3, NULL);
}
