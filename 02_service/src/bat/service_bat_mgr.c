#include "service_bat_mgr.h"
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "bsp_bat_adc.h"
#include "bsp_bat_hw.h"
#include "bsp_fuel_gauge.h"

static const char *TAG = "BAT_MGR";

static bat_state_t s_state = BAT_ST_IDLE;
static float s_voltage = 0.0f;
static float s_current_ma = 0.0f;
static float s_temp_c = 25.0f;
static uint32_t s_fault_flags = 0;
static bool s_charging = false;

static bool s_low_flag = false;
static bool s_critical_flag = false;

/**
 * @brief 电压趋势判断充电（IP2366 读不到时的降级方案）
 */
static bool detect_charging_by_voltage(void)
{
    static float last_v = 0;
    static int rising_cnt = 0;
    static int stable_cnt = 0;
    bool charging = false;

    if (s_voltage > last_v + 0.05f) {
        rising_cnt++;
        stable_cnt = 0;
        if (rising_cnt > 3) charging = true;
    } else if (fabsf(s_voltage - last_v) < 0.02f) {
        stable_cnt++;
        rising_cnt = 0;
    } else {
        rising_cnt = 0;
    }
    last_v = s_voltage;

    if (s_voltage > VBAT_FULL - 0.3f && stable_cnt > 30) {
        charging = false;
    }
    return charging;
}

/**
 * @brief 控制输出开关 TODO: 填实际 GPIO
 */
static void set_output(bool enable)
{
    (void)enable;
}

/**
 * @brief 状态动作
 */
static void state_action(bat_state_t st)
{
    switch (st) {
    case BAT_ST_IDLE:
    case BAT_ST_CHARGING:
    case BAT_ST_FULL:
        set_output(true);
        break;
    case BAT_ST_LOW_BATT:
        set_output(true);
        break;
    case BAT_ST_CRITICAL:
        break;
    case BAT_ST_PROTECT_OV:
    case BAT_ST_PROTECT_UV:
    case BAT_ST_PROTECT_OC:
    case BAT_ST_PROTECT_TEMP:
    case BAT_ST_FAULT_LATCH:
        set_output(false);
        break;
    default:
        break;
    }
}

/**
 * @brief 状态机核心
 */
static void state_machine_step(void)
{
    float soc = bat_soc_get();

    bsp_fuel_gauge_status_t fg;
    if (bsp_fuel_gauge_is_present() && bsp_fuel_gauge_read_status(&fg) == ESP_OK) {
        s_charging = fg.charging;
        if (fg.temp_valid) {
            s_temp_c = fg.temp_c;
        }
    } else {
        s_charging = detect_charging_by_voltage();
    }

    if (soc < SOC_LOW)              s_low_flag = true;
    if (soc > SOC_LOW_RECOVER)      s_low_flag = false;
    if (soc < SOC_CRITICAL)         s_critical_flag = true;
    if (soc > SOC_CRITICAL_RECOVER) s_critical_flag = false;

    bool sw_ov = (s_voltage > VBAT_OV_LIMIT);
    bool sw_uv = (s_voltage < VBAT_UV_LIMIT);
    bool sw_oc = (s_current_ma > OVER_CURRENT_MA);
    bool sw_temp_chg = (s_temp_c < TEMP_CHG_MIN || s_temp_c > TEMP_CHG_MAX);
    bool sw_temp_dis = (s_temp_c < TEMP_DISCHG_MIN ||
                        s_temp_c > TEMP_DISCHG_MAX);

    switch (s_state) {
    case BAT_ST_IDLE:
        if (sw_ov)                  s_state = BAT_ST_PROTECT_OV;
        else if (sw_uv)             s_state = BAT_ST_PROTECT_UV;
        else if (sw_oc)             s_state = BAT_ST_PROTECT_OC;
        else if (sw_temp_dis)       s_state = BAT_ST_PROTECT_TEMP;
        else if (s_charging)        s_state = BAT_ST_CHARGING;
        else if (s_critical_flag)   s_state = BAT_ST_CRITICAL;
        else if (s_low_flag)        s_state = BAT_ST_LOW_BATT;
        break;

    case BAT_ST_CHARGING:
        if (sw_ov)                  s_state = BAT_ST_PROTECT_OV;
        else if (sw_temp_chg)       s_state = BAT_ST_PROTECT_TEMP;
        else if (sw_oc)             s_state = BAT_ST_PROTECT_OC;
        else if (!s_charging) {
            if (s_voltage > VBAT_FULL - 0.3f) s_state = BAT_ST_FULL;
            else s_state = BAT_ST_IDLE;
        }
        break;

    case BAT_ST_FULL:
        if (s_voltage < VBAT_RECHARGE) s_state = BAT_ST_CHARGING;
        else if (!s_charging)          s_state = BAT_ST_IDLE;
        break;

    case BAT_ST_LOW_BATT:
        if (s_charging)             s_state = BAT_ST_CHARGING;
        else if (sw_uv)             s_state = BAT_ST_PROTECT_UV;
        else if (s_critical_flag)   s_state = BAT_ST_CRITICAL;
        else if (!s_low_flag)       s_state = BAT_ST_IDLE;
        break;

    case BAT_ST_CRITICAL:
        if (s_charging)             s_state = BAT_ST_CHARGING;
        else if (sw_uv)             s_state = BAT_ST_PROTECT_UV;
        else if (!s_critical_flag)  s_state = BAT_ST_IDLE;
        break;

    case BAT_ST_PROTECT_OV:  s_fault_flags |= (1 << 0); s_state = BAT_ST_FAULT_LATCH; break;
    case BAT_ST_PROTECT_UV:  s_fault_flags |= (1 << 1); s_state = BAT_ST_FAULT_LATCH; break;
    case BAT_ST_PROTECT_TEMP:s_fault_flags |= (1 << 2); s_state = BAT_ST_FAULT_LATCH; break;
    case BAT_ST_PROTECT_OC:  s_fault_flags |= (1 << 3); s_state = BAT_ST_FAULT_LATCH; break;

    case BAT_ST_FAULT_LATCH:
        if (!sw_ov && !sw_uv && !sw_oc && !sw_temp_chg && !sw_temp_dis) {
            s_fault_flags = 0;
            s_state = BAT_ST_IDLE;
        }
        break;
    default: s_state = BAT_ST_IDLE; break;
    }

    state_action(s_state);
}

/**
 * @brief 估算剩余分钟
 */
static uint16_t estimate_remain_min(void)
{
    if (s_current_ma < 50.0f) return 0xFFFF;
    float remain_h = (bat_soc_get() / 100.0f) * BAT_CAPACITY_MAH
                     / s_current_ma;
    float min = remain_h * 60.0f;
    if (min > 65534) min = 65534;
    return (uint16_t)min;
}

/**
 * @brief BLE 上报（弱符号，由 ble 模块实现）
 */
__attribute__((weak))
void bat_ble_notify(const bat_status_payload_t *p)
{
    (void)p;
}

static void report_ble(void)
{
    static uint32_t last_ms = 0;
    static bat_state_t last_st = BAT_ST_IDLE;
    uint32_t now_ms = esp_timer_get_time() / 1000;

    bool need = (s_state != last_st) || (now_ms - last_ms > 5000);
    if (!need) return;

    bat_status_payload_t p = {
        .soc        = (uint8_t)bat_soc_get(),
        .voltage_mv = (uint16_t)(s_voltage * 1000),
        .current_ma = (int16_t)s_current_ma,
        .temp_c     = (int8_t)s_temp_c,
        .chg_state  = (uint8_t)s_state,
        .fault_flags= (uint8_t)s_fault_flags,
        .remain_min = estimate_remain_min(),
    };
    bat_ble_notify(&p);

    last_ms = now_ms;
    last_st = s_state;
}

/**
 * @brief 电池管理主任务
 */
void bat_mgr_task(void *arg)
{
    ESP_LOGI(TAG, "电池管理任务启动");

    while (1) {
        s_voltage    = bat_adc_get_voltage();
        s_current_ma = bat_adc_get_current_ma();

        static bool first = true;
        if (first) {
            bat_soc_set((float)voltage_to_soc(s_voltage));
            first = false;
        }

        coulomb_update(s_current_ma, s_charging);
        state_machine_step();
        report_ble();

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/**
 * @brief 初始化
 */
esp_err_t bat_mgr_init(void)
{
    /*
     * ADC 已由 device_init() 初始化；这里只初始化电量计，避免重复创建 ADC 单元。
     */
    esp_err_t ret = bsp_fuel_gauge_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "fuel gauge init failed: %s", esp_err_to_name(ret));
    }

    s_voltage = bat_adc_get_voltage();
    ESP_LOGI(TAG, "初始化完成: v=%.2fV, fuel_gauge=%s",
             s_voltage, bsp_fuel_gauge_is_present() ? "存在" : "不存在");
    return ESP_OK;
}

bat_state_t bat_mgr_get_state(void)   { return s_state; }
int         bat_mgr_get_soc(void)     { return (int)bat_soc_get(); }
float       bat_mgr_get_voltage(void) { return s_voltage; }
float       bat_mgr_get_current(void) { return s_current_ma; }