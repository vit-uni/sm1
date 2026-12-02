#include "bsp_bat_ip2366.h"

#include <math.h>
#include <string.h>

#include "hal_i2c.h"
#include "bsp_bat_hw.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

#undef TAG
#define TAG "IP2366"

/* ============================================================================
 * IP2366 寄存器访问实现
 * ============================================================================
 *
 * 【本文件职责】
 * 只负责「按 IP2366 手册把寄存器读出来并解释成物理量」，不含业务判断
 * （低电保护、SOC 估算等都在 02_service/bat）。写寄存器能力当前未开放：
 * 本工程不修改充电参数，充电策略由 IP2366 内部状态机与外接电阻决定。
 *
 * 【一次寄存器读的完整时序】
 *   1) 检查 INT：为低说明器件忙，直接返回 ESP_ERR_INVALID_STATE（放弃本次）；
 *   2) START → 0xEA(addr+W) → reg(1 字节)
 *      → Repeated START → 0xEB(addr+R) → data(1 字节) → STOP
 *      （由 05_hal/hal_i2c.c 的 write_read 用硬件 Repeated START 完成）；
 *   3) 事务结束后延时 IP2366_I2C_BYTE_DELAY_US（100us，手册要求 ≥50us）；
 *   4) 16 位量再读一次高字节，用「先低后高」锁存保证同一采样时刻。
 *
 * 【为什么每次事务前都要查 INT（而不是按周期批量读）】
 * 手册规定「检测到 INT 变低后 16ms 内必须停止访问」。若一次连续读 14 个字节
 * 再来判断，可能已经在窗口内继续访问了。单次事务约 0.5ms，事务前查一次 INT
 * 即可保证不越界；代价是撞上忙碌窗口就跳过本次采样，由上层 1s 周期自然重试。
 *
 * 【失败语义（调用方必须区分）】
 *   ESP_ERR_INVALID_STATE：撞 INT 窗口，预期内跳过，不是故障，不打告警；
 *   ESP_ERR_NOT_FOUND    ：器件不在线（未焊/未上电/地址错）；
 *   其他                ：总线错误（无应答、超时、总线忙）。
 * ========================================================================== */

/* IP2366_I2C.pdf V1.14 寄存器地址（8 位寄存器地址，不是 16 位）。 */
#define IP2366_REG_STATE_CTL0       0x31   /* 充电状态机：[2:0]状态 [3]放电输出 [4]充满 [5]充电中 */
#define IP2366_REG_STATE_CTL2       0x33   /* 输入侧：[7]Vbus有电 [6]Vbus过压 [2:0]输入电压档位 */
#define IP2366_REG_TYPEC_STATE      0x34   /* Type-C：[7]Sink [6]Src [5]SrcPD [4]SinkPD */
#define IP2366_REG_STATE_CTL3       0x38   /* 故障标志：[5]Vsys过流 [4]Vsys短路，其余位保留 */
#define IP2366_REG_BATV_L           0x50   /* 电池电压低字节（mV），必须先读 */
#define IP2366_REG_BATV_H           0x51   /* 电池电压高字节 */
#define IP2366_REG_VSYSV_L          0x52   /* 系统电压低字节（mV），必须先读 */
#define IP2366_REG_VSYSV_H          0x53   /* 系统电压高字节 */
#define IP2366_REG_IBAT_L           0x6E   /* 电池电流低字节（mA，有符号），必须先读 */
#define IP2366_REG_IBAT_H           0x6F   /* 电池电流高字节 */
#define IP2366_REG_ISYS_L           0x70   /* 系统电流低字节（mA，有符号），必须先读 */
#define IP2366_REG_ISYS_H           0x71   /* 系统电流高字节 */
#define IP2366_REG_NTC_CTRL         0x77   /* NTC 控制：[7]激励电流 0=20uA 1=80uA */
#define IP2366_REG_VGPIO0_L         0x78   /* NTC 引脚电压低字节（mV），必须先读 */
#define IP2366_REG_VGPIO0_H         0x79   /* NTC 引脚电压高字节 */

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

/*
 * Chg_Vbus 档位 → 输入电压（mV），见 0x33[2:0]。
 * 索引即寄存器原始码：
 *   0 → 无输入(VBUS 未插入/未选中)   1 → 5V    2 → 7V    3 → 9V
 *   4 → 12V                          5 → 15V   6 → 20V   7 → 28V
 * 注意：这是「协商后的输入电压档位」，不等于实测 Vbus；需要实测值请走 ADC 通道。
 */
static const uint16_t s_vbus_mv_table[8] = {
    0, 5000, 7000, 9000, 12000, 15000, 20000, 28000
};

static bool s_present;      /* 最近一次 probe 的结果：器件是否在线 */
static bool s_int_inited;   /* INT 引脚是否已配置成功，未配置时跳过窗口检查 */

/**
 * @brief 轮询等待 INT 进入「允许 I2C 通信」电平（手册：持续为高 100ms 之后才可访问）
 *
 * 纯软件轮询，不依赖中断；步进 5ms、总超时由调用方给（init 里用 120ms）。
 * 用 esp_rom_delay_us 而非 vTaskDelay：init 可能在任何任务上下文调用，
 * 且此等待仅百毫秒级，避免引入调度依赖。
 *
 * @param timeout_ms 最长等待时间（ms）
 * @return ESP_OK 已就绪；ESP_ERR_TIMEOUT 超时（调用方决定是否继续）
 */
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

/**
 * @brief 读 16 位物理量（低字节寄存器地址 → 高字节寄存器地址为 reg_low+1）
 *
 * 为什么必须先读低字节：
 *   IP2366 内部在「低字节被读出」的瞬间锁存高字节并刷新为新采样；
 *   若先读高字节，再读低字节时器件可能已经更新，导致拼接出跨采样时刻的错值
 *   （表现为电压/电流偶发跳变）。手册对该顺序有明确要求。
 *
 * 拼接方式：value = (高字节 << 8) | 低字节。电流值按有符号解释由调用方处理。
 *
 * @param reg_low 低 8 位寄存器地址（高字节固定为 reg_low + 1）
 * @param value   输出 16 位原始值，不能为 NULL
 *
 * @return ESP_OK 成功；其他为任一字节读取失败的原因（ESP_ERR_INVALID_STATE 表示撞 INT 窗口）
 */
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
    esp_err_t ret = hal_i2c_write_read(IP2366_I2C_ADDR, &reg, 1, value, 1);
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
    esp_err_t ret = hal_i2c_init();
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
     * INT 引脚是否已接硬件尚未最终确认（见 bsp_bat_hw.h 的 TODO）：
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

    ret = hal_i2c_probe(IP2366_I2C_ADDR);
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

/**
 * @brief 读取一帧完整状态并转换成物理量
 *
 * 读取计划（共 14 次单字节事务，任一步失败立即跳 fail）：
 *   ┌────────────┬──────────────────────────┬─────────────────────────┐
 *   │ 寄存器      │ 含义                      │ 转换                     │
 *   ├────────────┼──────────────────────────┼─────────────────────────┤
 *   │ 0x31       │ 充电状态机                │ 位域拆分，见下方         │
 *   │ 0x33       │ 输入侧状态                │ 位域 + 档位表 → vbus_mv  │
 *   │ 0x34       │ Type-C 连接状态            │ 位域拆分                │
 *   │ 0x38       │ 故障标志                  │ 位域拆分 + 保留原始值     │
 *   │ 0x77       │ NTC 控制                  │ 仅取激励电流位            │
 *   │ 0x50/0x51  │ 电池电压（mV）             │ 低字节先读，直接使用      │
 *   │ 0x52/0x53  │ 系统电压（mV）             │ 低字节先读，直接使用      │
 *   │ 0x6E/0x6F  │ 电池电流（mA，有符号）      │ 强转 int16_t             │
 *   │ 0x70/0x71  │ 系统电流（mA，有符号）      │ 强转 int16_t             │
 *   │ 0x78/0x79  │ NTC 引脚电压（mV）         │ 配合 0x77 用 B 值算温度   │
 *   └────────────┴──────────────────────────┴─────────────────────────┘
 *
 * 语义合成（业务层直接用这几个，避免各自解释位定义）：
 *   full        = chg_end(0x31[4]) 或 chg_state == 5
 *   charging    = chg_en(0x31[5]) && !full
 *   discharging = output_en(0x31[3]) && !chg_en
 *
 * 注意：本函数会 memset 整个结构体，调用方不需要预先清零。
 *
 * @param st 输出状态，不能为 NULL
 * @return 见 bsp_bat_ip2366.h 的同名接口说明
 */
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

    /* 0x31 STATE_CTL0 位域拆分：
     *   [2:0] chg_state  0=待机 1=涓流 2=恒流 3=恒压 4=等待 5=充满 6=超时
     *   [3]   output_en  放电输出已打开（对外供电）
     *   [4]   chg_end    充满标志
     *   [5]   chg_en     充电中标志
     *   [7:6] 保留
     */
    st->chg_state = state0 & 0x07;
    st->chg_en = ((state0 >> 5) & 0x01) != 0;
    st->chg_end = ((state0 >> 4) & 0x01) != 0;
    st->output_en = ((state0 >> 3) & 0x01) != 0;

    /* 由原始位合成业务语义，避免上层各自拼：
     *   full        = 充满标志 或 状态机到达「充满」
     *   charging    = 正在充电且尚未充满（充满后 chg_en 可能仍为 1，必须排除）
     *   discharging = 放电输出打开且不在充电（充电时 output_en 也可能是 1）
     */
    st->full = st->chg_end || (st->chg_state == 5);
    st->charging = st->chg_en && !st->full;
    st->discharging = st->output_en && !st->chg_en;

    /* 0x33 STATE_CTL2 位域拆分：
     *   [7]   vbus_ok       Vbus 有电（插了适配器/对外供电有效）
     *   [6]   vbus_ov       Vbus 过压
     *   [2:0] chg_vbus_code 协商后的输入电压档位，查 s_vbus_mv_table 得 mV
     */
    st->vbus_ok = ((state2 >> 7) & 0x01) != 0;
    st->vbus_ov = ((state2 >> 6) & 0x01) != 0;
    st->chg_vbus_code = state2 & 0x07;
    st->vbus_mv = s_vbus_mv_table[st->chg_vbus_code];

    /* 0x34 TYPEC_STATE 位域拆分：
     *   [7] Sink 接入（本机作为受电方）  [6] Src 接入（本机对外供电）
     *   [5] Src PD 连接                  [4] Sink PD 连接
     */
    st->sink_ok = ((typec >> 7) & 0x01) != 0;
    st->src_ok = ((typec >> 6) & 0x01) != 0;
    st->src_pd_ok = ((typec >> 5) & 0x01) != 0;
    st->sink_pd_ok = ((typec >> 4) & 0x01) != 0;

    /* 0x38 STATE_CTL3 故障标志（只解释本工程需要的两位）：
     *   [5] Vsys 输出过流   [4] Vsys 输出短路
     * 其余位保留在 st->fault 原始值中，供后续按手册扩展，不在此处猜测含义。
     */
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
