#include "bat_ip2366.h"

#include <math.h>
#include <string.h>

#include "bsp_i2c.h"
#include "bat_hw.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

#undef TAG
#define TAG "IP2366"

/* IP2366_I2C.pdf V1.14 寄存器地址（8 位寄存器地址，不是 16 位）。 */
#define IP2366_REG_STATE_CTL0       0x31
#define IP2366_REG_STATE_CTL2       0x33
#define IP2366_REG_TYPEC_STATE      0x34
#define IP2366_REG_STATE_CTL3       0x38
#define IP2366_REG_BATV_L           0x50
#define IP2366_REG_BATV_H           0x51
#define IP2366_REG_VSYSV_L          0x52
#define IP2366_REG_VSYSV_H          0x53
#define IP2366_REG_IBAT_L           0x6E
#define IP2366_REG_IBAT_H           0x6F
#define IP2366_REG_ISYS_L           0x70
#define IP2366_REG_ISYS_H           0x71
#define IP2366_REG_NTC_CTRL         0x77
#define IP2366_REG_VGPIO0_L         0x78
#define IP2366_REG_VGPIO0_H         0x79

/*
 * 手册 I2C Write/Read 时序图标注：字节组之间、以及 Restart 之前的最小间隔为 50us。
 * 这里取 2 倍余量 100us（原实现取 1ms，一次全状态读取多用约 14ms）。
 * 若上板出现偶发读错，优先回退到 200~1000us 验证是否为间隔不足。
 */
#define IP2366_I2C_BYTE_DELAY_US    100

/*
 * 手册对 IP2366 通信窗口的约束：
 *   1) INT 引脚持续为高 100ms 之后，MCU 才可以进行 I2C 通信；
 *   2) MCU 检测到 INT 为低后，16ms 内需要停止访问 I2C。
 * 单次事务（START..STOP）约 0.5ms，因此“每次事务前检查 INT”即可满足第 2 条。
 */
#define IP2366_INT_READY_TIMEOUT_MS 120
#define IP2366_INT_POLL_STEP_US     5000

/* Chg_Vbus 档位 → 输入电压（mV），见 0x33[2:0]。 */
static const uint16_t s_vbus_mv_table[8] = {
    0, 5000, 7000, 9000, 12000, 15000, 20000, 28000
};

static bool s_present;
static bool s_int_inited;   /* INT 引脚是否已配置成功，未配置时跳过窗口检查 */

/* 轮询等待 INT 到达“允许通信”电平（手册：持续为高 100ms 之后才可访问 I2C） */
static esp_err_t ip2366_wait_int_ready(uint32_t timeout_ms)
{
    uint32_t waited_us = 0;
    const uint32_t timeout_us = timeout_ms * 1000U;

    while (!ip2366_int_ready()) {
        if (waited_us >= timeout_us) {
            return ESP_ERR_TIMEOUT;
        }
        esp_rom_delay_us(IP2366_INT_POLL_STEP_US);
        waited_us += IP2366_INT_POLL_STEP_US;
    }

    return ESP_OK;
}

static esp_err_t ip2366_read_u16_low_first(uint8_t reg_low, uint16_t *value)
{
    if (value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t low = 0;
    uint8_t high = 0;

    /* 手册要求：同一物理量的低 8 位必须先读，才能锁存高 8 位。 */
    esp_err_t ret = ip2366_read_reg8(reg_low, &low);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = ip2366_read_reg8((uint8_t)(reg_low + 1), &high);
    if (ret != ESP_OK) {
        return ret;
    }

    *value = ((uint16_t)high << 8) | low;
    return ESP_OK;
}

esp_err_t ip2366_read_reg8(uint8_t reg, uint8_t *value)
{
    if (value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /*
     * 手册要求：检测到 INT 为低后 16ms 内必须停止访问 I2C。
     * 单次事务约 0.5ms，因此在事务前检查一次 INT 就能保证不越窗口：
     * INT 为低说明器件正在忙/即将休眠，本次采样直接放弃（上层按读取失败降级），
     * 不去等待、也不重试，避免把总线访问拖进 16ms 窗口。
     * INT 引脚未配置成功时（s_int_inited=false）跳过检查，保持旧的可用性。
     */
    if (s_int_inited && !ip2366_int_ready()) {
        return ESP_ERR_INVALID_STATE;
    }

    /*
     * i2c_master_transmit_receive 会产生“写寄存器地址 + 重复起始 + 读数据”，
     * ESP32-S3 I2C 硬件支持 IP2366 读请求后的时钟拉伸，因此这里不再手工插
     * 50us 等待；每字节后的间隔延时按手册要求保留（见 IP2366_I2C_BYTE_DELAY_US）。
     */
    esp_err_t ret = bsp_i2c_write_read(IP2366_I2C_ADDR, &reg, 1, value, 1);
    esp_rom_delay_us(IP2366_I2C_BYTE_DELAY_US);
    return ret;
}

esp_err_t ip2366_int_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << IP2366_INT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    esp_err_t ret = gpio_config(&cfg);
    if (ret != ESP_OK) {
        s_int_inited = false;
        ESP_LOGE(TAG, "INT GPIO%d init failed: %s",
                 (int)IP2366_INT_GPIO, esp_err_to_name(ret));
        return ret;
    }

    s_int_inited = true;
    ESP_LOGI(TAG, "INT GPIO%d initialized, level=%d",
             (int)IP2366_INT_GPIO, gpio_get_level(IP2366_INT_GPIO));
    return ESP_OK;
}

bool ip2366_int_ready(void)
{
    return gpio_get_level(IP2366_INT_GPIO) == IP2366_INT_ACTIVE_LEVEL;
}

esp_err_t ip2366_init(void)
{
    esp_err_t ret = bsp_i2c_init();
    if (ret != ESP_OK) {
        s_present = false;
        ESP_LOGE(TAG, "I2C bus init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /*
     * 手册要求：INT 持续为高 100ms 之后 MCU 才可以进行 I2C 通信。
     * 因此把 INT 引脚配置前移到 probe 之前，并轮询等待就绪，
     * 解决冷启动/器件热插拔后“首帧无应答(NOT_FOUND)”的问题。
     *
     * INT 引脚是否已接硬件尚未最终确认（见 bat_hw.h 的 TODO）：
     * 等待超时只告警、仍继续 probe，避免没有 INT 的样机直接失去电量计功能。
     */
    ret = ip2366_int_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "INT GPIO%d init failed: %s, probe anyway",
                 (int)IP2366_INT_GPIO, esp_err_to_name(ret));
    } else {
        ret = ip2366_wait_int_ready(IP2366_INT_READY_TIMEOUT_MS);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "INT not ready in %d ms (level=%d), probe anyway",
                     IP2366_INT_READY_TIMEOUT_MS, gpio_get_level(IP2366_INT_GPIO));
        } else {
            ESP_LOGI(TAG, "INT ready, level=%d", gpio_get_level(IP2366_INT_GPIO));
        }
    }

    ret = bsp_i2c_probe(IP2366_I2C_ADDR);
    if (ret != ESP_OK) {
        s_present = false;
        ESP_LOGW(TAG, "IP2366 not found at 0x%02X (%s), battery service will fall back",
                 IP2366_I2C_ADDR, esp_err_to_name(ret));
        return ESP_ERR_NOT_FOUND;
    }

    s_present = true;

    ip2366_status_t st;
    ret = ip2366_read_status(&st);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG,
                 "IP2366 online: VBAT=%umV IBAT=%dmA VSYS=%umV %s%s VBUS=%umV chg_state=%u",
                 st.vbat_mv, st.ibat_ma, st.vsys_mv,
                 st.charging ? "CHARGING" : "NOT_CHARGING",
                 st.full ? "/FULL" : "",
                 st.vbus_mv, st.chg_state);
    } else {
        ESP_LOGW(TAG, "IP2366 detected but status read failed: %s",
                 esp_err_to_name(ret));
    }

    return ESP_OK;
}

bool ip2366_is_present(void)
{
    return s_present;
}

esp_err_t ip2366_read_status(ip2366_status_t *st)
{
    if (st == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(st, 0, sizeof(*st));
    st->present = s_present;

    if (!s_present) {
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t state0 = 0;
    uint8_t state2 = 0;
    uint8_t typec = 0;
    uint8_t fault = 0;
    uint8_t ntc_ctrl = 0;
    uint16_t vbat_mv = 0;
    uint16_t vsys_mv = 0;
    uint16_t ibat_raw = 0;
    uint16_t isys_raw = 0;
    uint16_t ntc_mv = 0;

    esp_err_t ret = ip2366_read_reg8(IP2366_REG_STATE_CTL0, &state0);
    if (ret != ESP_OK) goto fail;
    ret = ip2366_read_reg8(IP2366_REG_STATE_CTL2, &state2);
    if (ret != ESP_OK) goto fail;
    ret = ip2366_read_reg8(IP2366_REG_TYPEC_STATE, &typec);
    if (ret != ESP_OK) goto fail;
    ret = ip2366_read_reg8(IP2366_REG_STATE_CTL3, &fault);
    if (ret != ESP_OK) goto fail;
    ret = ip2366_read_reg8(IP2366_REG_NTC_CTRL, &ntc_ctrl);
    if (ret != ESP_OK) goto fail;

    ret = ip2366_read_u16_low_first(IP2366_REG_BATV_L, &vbat_mv);
    if (ret != ESP_OK) goto fail;
    ret = ip2366_read_u16_low_first(IP2366_REG_VSYSV_L, &vsys_mv);
    if (ret != ESP_OK) goto fail;
    ret = ip2366_read_u16_low_first(IP2366_REG_IBAT_L, &ibat_raw);
    if (ret != ESP_OK) goto fail;
    ret = ip2366_read_u16_low_first(IP2366_REG_ISYS_L, &isys_raw);
    if (ret != ESP_OK) goto fail;
    ret = ip2366_read_u16_low_first(IP2366_REG_VGPIO0_L, &ntc_mv);
    if (ret != ESP_OK) goto fail;

    st->chg_state = state0 & 0x07;
    st->chg_en = ((state0 >> 5) & 0x01) != 0;
    st->chg_end = ((state0 >> 4) & 0x01) != 0;
    st->output_en = ((state0 >> 3) & 0x01) != 0;

    st->full = st->chg_end || (st->chg_state == 5);
    st->charging = st->chg_en && !st->full;
    st->discharging = st->output_en && !st->chg_en;

    st->vbus_ok = ((state2 >> 7) & 0x01) != 0;
    st->vbus_ov = ((state2 >> 6) & 0x01) != 0;
    st->chg_vbus_code = state2 & 0x07;
    st->vbus_mv = s_vbus_mv_table[st->chg_vbus_code];

    st->sink_ok = ((typec >> 7) & 0x01) != 0;
    st->src_ok = ((typec >> 6) & 0x01) != 0;
    st->src_pd_ok = ((typec >> 5) & 0x01) != 0;
    st->sink_pd_ok = ((typec >> 4) & 0x01) != 0;

    st->fault = fault;
    st->fault_vsys_oc = ((fault >> 5) & 0x01) != 0;
    st->fault_vsys_scd = ((fault >> 4) & 0x01) != 0;

    st->vbat_mv = vbat_mv;
    st->vsys_mv = vsys_mv;
    st->ibat_ma = (int16_t)ibat_raw;
    st->isys_ma = (int16_t)isys_raw;
    st->ntc_mv = ntc_mv;

#if IP2366_HAS_NTC
    /* NTC 电流：0x77[7]=0 → 20uA，1 → 80uA。 */
    if (ntc_mv > 0 && ntc_mv < 3300) {
        const float current_ua = (ntc_ctrl & 0x80) ? 80.0f : 20.0f;
        const float r_ntc = ((float)ntc_mv * 1000.0f) / current_ua;

        if (r_ntc > 100.0f && r_ntc < 1000000.0f) {
            const float inv_t = (1.0f / 298.15f) +
                                (logf(r_ntc / IP2366_NTC_R25) / IP2366_NTC_BETA);
            if (inv_t > 0.0f) {
                const float temp_c = (1.0f / inv_t) - 273.15f;
                if (temp_c >= -40.0f && temp_c <= 125.0f) {
                    st->temp_c = (int16_t)lroundf(temp_c);
                    st->temp_valid = true;
                }
            }
        }
    }
#else
    (void)ntc_ctrl;
#endif

    st->valid = true;
    return ESP_OK;

fail:
    st->valid = false;
    /*
     * ESP_ERR_INVALID_STATE 表示本次采样撞上 INT 低电平窗口（手册要求 16ms 内停止访问），
     * 属于预期内的“本次不采”，不算故障，不打告警以免 1s 周期采样刷屏。
     */
    if (ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "register read failed: %s", esp_err_to_name(ret));
    }
    return ret;
}
