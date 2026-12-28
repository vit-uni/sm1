/**
 * @file bsp_bat_adc.c
 * @brief 电池 ADC 采集实现：电池电压（GPIO14/ADC2_CH3）+ 电机支路电流（GPIO17/ADC2_CH6）
 *
 * 硬件说明（按原理图确认）：
 *   电池电压：VBAT_N 经 R66/R68 分压 → V_BAT → GPIO14（ADC2_CH3）
 *   电机电流：R11 = 10mΩ 串在 VBAT_N 与 V_MOTOR 之间，INA199A1 开尔文取样，
 *             增益 50，输出 VOUT 经 R26 100Ω → GPIO17（ADC2_CH6；旧板为 GPIO1/ADC1_CH0）
 *   通用通道（FAN NTC）：GPIO8（ADC1_CH7）→ 走独立 ADC1 单元，见 s_adc_handle_ntc
 *
 * 【重要：这一路是电池总放电电流的三路之一，不是全部】
 *   R11 只串在电机支路上，主控、屏幕、LDO 的功耗不经过它。
 *   依据《2.5.1、电流走向和SOC电流积分分析》，电池总放电电流由三路合成：
 *     I_dis = I_motor(本文件) + IBAT(IP2366 0x6E) + I_SYS(系统负载模型)
 *   因此本文件单独不能用于 SOC 积分；它是堵转判定、负载自适应的直接依据，
 *   也是 SOC 库仑积分里电机这一项的来源。
 */

#include "bsp_bat_adc.h"
#include "common.h"
#include "bsp_bat_hw.h"

#include <math.h>
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#undef TAG
#define TAG "BAT_ADC"

/*==============================================================================
 * 硬件配置（单元/通道/分压比/INA199 参数见 bsp_bat_hw.h）
 *============================================================================*/

/*
 * 衰减倍数（量程）：
 *   ADC_ATTEN_DB_12 表示 12dB 衰减，输入量程约 0~3.1V（接近芯片满量程 3.3V）。
 *   选它是因为电池满压时分压后的 V_BAT ≈ 1.56V（24.9V × 20/320），
 *   V_BAT(VADC) = VBAT_N*(R68/(R66+R68))= 24.9 * (20/320) = 1.56V
 *   12dB 量程(0~3.1V)能容纳；实际用 6dB(0~2.2V)也够且分辨率更好，暂保留 12dB。
 *   dB（分贝）是对数单位，dB（分贝）是对数单位
 *   衰减 x dB = 缩小到 10^(-x/20) 倍：所以 12dB = 10^(-12/20) ≈ 0.25 = 1/4
 *   12dB 衰减 = 电压除以约 4 倍：3.1V ÷ 4 ≈ 0.78V  （在 1.1V 基准范围内）
 *   完整关系：24.9V →（外部分压 ÷16）→ 1.56V →（内部衰减 ÷4）→ 0.39V → 1.1V 基准量化。
 */
#define BAT_ADC_ATTEN       ADC_ATTEN_DB_12      /* 12dB 衰减，量程约 0~3.1V */

/*
 * 采样位宽：12bit，原始值范围 0~4095。
 *   位宽越高分辨率越高、读数噪声越小；代价是单次转换稍慢（us 级，可忽略）。
 *   12bit 是 ESP32-S3 ADC 的最高分辨率，配合软件滤波已足够本场景使用。
 *
 * 【分辨率 vs 有效精度，二者不是一回事】
 *   - 分辨率（本宏）：12bit = 2^12 = 4096 级。
 *       满量程约 3.1V 下，引脚 1 LSB ≈ 3100mV / 4096 ≈ 0.76mV；
 *       折算回电池电压还要乘分压比 16，即电池电压 1 LSB ≈ 0.76mV × 16 ≈ 12.2mV。
 *   - 有效精度（ENOB）：ESP32 系列 ADC 线性度与噪声较差，实际有效位数一般只有
 *       约 9bit（甚至更低），远达不到标称 12bit，引脚上真实可用精度约 10mV 量级。
 *       这正是下方 BAT_ADC_SAMPLE_NUM 软件滤波要解决的：多次取平均压噪声、抬高有效精度。
 */
#define BAT_ADC_BITWIDTH    ADC_BITWIDTH_12

/*
 * 软件滤波采样次数：连续采样 N 次取平均，抑制 ADC 随机抖动。
 *   N 越大越平滑，但单次读取耗时线性增加（每次读取 = N 次转换）。
 *   8 次是平滑度与读取耗时（本文件每次读取多花 8×转换时间）之间的折中。
 */
#define BAT_ADC_SAMPLE_NUM  8

/*
 * 电压通道采样前的建立时间（软件延迟，单位 µs）。
 *
 * 【实际硬件（按原理图）】分压节点 VBAT_N → R66(300K) → 节点 → R68(20K) → GND，
 * 节点上已并联 C56(0.1µF) 去耦电容，并经 R67(1K) 送 ADC 引脚（GPIO14）。
 * 因此采样电容 Csh(≈12pF) 的实际充电路径是 C56 → R67 → Csh，
 * 充电时间常数 τ = R67 × Csh ≈ 1K × 12pF ≈ 12ns（纳秒级），
 * 远小于硬件采样窗口，采样瞬间从本地 C56 取电、几乎不跌（ΔV ≈ Csh/C56 ≈ 0.012%）。
 * 本 1ms 延迟理论上已非必需，仅作为通道切换后的保险性等待，无害可保留。
 */
#define BAT_ADC_SETTLE_US   1000


/* INA199 零点标定的采样次数与采样间隔 */
#define BAT_ADC_ZERO_SAMPLE_NUM 64
#define BAT_ADC_ZERO_SAMPLE_GAP_US 200

/*
 * 电流死区：低于该值视为 0（扣零点后的残余噪声 + 温漂）。
 *
 * 死区预算 = 残余噪声 + INA199A1 失调温漂：
 *   - 残余噪声：64 次平均后约 0.5mA；
 *   - 温漂（INA199A1 数据手册最大 0.5µV/°C，÷10mΩ = 50µA/°C）：
 *     温度相对标定点漂移 45°C 时贡献约 2.25mA。
 *   合计约 2.75mA，故死区取 4mA 覆盖最大温漂 + 噪声后仍有余量。
 * 4mA 远小于负载检测阈值 CURRENT_THRESHOLD_A(0.1A)，不影响堵转/负载判断。
 */
#define BAT_ADC_CUR_DEADBAND_A  0.004f

/*
 * 零点标定的合理性上限：标定结果折算成电流后不得超过该值。
 * INA199A1 输入失调最大 ±150µV，折算 15mA，正常板应远低于 100mA。
 * 超过说明标定期间电机被意外启动（R11 上有真实电流），本次结果作废、下次重试。
 */
#define BAT_ADC_ZERO_MAX_OFFSET_A   0.1f

/*==============================================================================
 * 静态变量
 *============================================================================*/
static adc_oneshot_unit_handle_t s_adc_handle_cur = NULL;   /* 电机电流通道句柄（新板复用 ADC2 句柄） */
static adc_oneshot_unit_handle_t s_adc_handle_vbat = NULL;  /* ADC2 单元句柄（电压 CH3 + 电流 CH6 共用） */
static adc_cali_handle_t         s_cali_handle_cur = NULL;  /* 电流校准句柄（复用 ADC2 校准） */
static adc_cali_handle_t         s_cali_handle_vbat = NULL; /* ADC2 校准句柄（共用） */

/*
 * 通用通道（FAN NTC 等）单独使用 ADC1 单元。
 * 注意：这些外设仍在 ADC1 上（FAN NTC = GPIO8 = ADC1_CH7），
 * 不能拿 ADC2 句柄去配 ADC_CHANNEL_7——ADC2_CH7 对应 GPIO18（B_EN 电机使能），
 * adc_oneshot_config_channel() 会把该脚切成模拟口，导致 B_EN 数字输出失效、电机无电。
 */
static adc_oneshot_unit_handle_t s_adc_handle_ntc = NULL;   /* ADC1 单元句柄（通用通道/ NTC） */
static adc_cali_handle_t         s_cali_handle_ntc = NULL;  /* ADC1 校准句柄 */

/* INA199 输出零点（V）：由 bat_adc_calibrate_zero() 写入，未标定时为 0 */
static float s_cur_zero_v = 0.0f;
static bool  s_zero_cal_done = false;

/* 最近一次电流采样时 INA199 的输出电压 VOUT（V），供日志/蓝牙观测 */
static volatile float s_cur_last_vout_v = 0.0f;

/*==============================================================================
 * 私有函数
 *============================================================================*/

/**
 * @brief 判断通道属于 ADC2 专用通道（电池电压/电机电流）
 */
static bool bat_adc_is_adc2_channel(adc_channel_t ch)
{
    return (ch == BAT_VOLT_CHANNEL) || (ch == CUR_ADC_CHANNEL);
}

/**
 * @brief 按需创建通用通道所在的 ADC1 单元及校准句柄（懒初始化，只建一次）
 *
 * FAN NTC 等通用通道仍在 ADC1 上（GPIO8 = ADC1_CH7）；ADC2 只服务 VBAT/CUR，
 * 两者不能用同一个句柄，否则会按 ADC2 通道号去配 GPIO（ADC2_CH7 = GPIO18 = B_EN）。
 */
static esp_err_t bat_adc_ntc_ensure(void)
{
    if (s_adc_handle_ntc != NULL)
        return ESP_OK;

    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    esp_err_t ret = adc_oneshot_new_unit(&init_cfg, &s_adc_handle_ntc);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "ADC1 unit init failed: %d", ret);
        s_adc_handle_ntc = NULL;
        return ret;
    }

    adc_cali_curve_fitting_config_t cali_cfg = {
        .atten    = BAT_ADC_ATTEN,
        .bitwidth = BAT_ADC_BITWIDTH,
    };
    cali_cfg.unit_id = ADC_UNIT_1;
    ret = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle_ntc);
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "ADC1 cali not supported, fallback to linear");
        s_cali_handle_ntc = NULL;
    }
    return ESP_OK;
}

/**
 * @brief 按通道选择 ADC 单元句柄与校准句柄
 *   VBAT → ADC2 电压句柄；CUR → ADC2 电流句柄；其它（NTC）→ ADC1 句柄
 */
static void bat_adc_select_handle(adc_channel_t ch,
                                  adc_oneshot_unit_handle_t *out_handle,
                                  adc_cali_handle_t *out_cali)
{
    if (ch == BAT_VOLT_CHANNEL)
    {
        *out_handle = s_adc_handle_vbat;
        *out_cali   = s_cali_handle_vbat;
    }
    else if (ch == CUR_ADC_CHANNEL)
    {
        *out_handle = s_adc_handle_cur;
        *out_cali   = s_cali_handle_cur;
    }
    else
    {
        (void)bat_adc_ntc_ensure();
        *out_handle = s_adc_handle_ntc;
        *out_cali   = s_cali_handle_ntc;
    }
}

/**
 * @brief 单次转换：读一次通道原始值，并换算成毫伏
 *
 * 这是本文件所有采样操作的底层出口，分两步：
 *   1. adc_oneshot_read() —— 触发一次硬件转换，拿到原始值 raw；
 *   2. raw → 毫伏        —— 有校准用校准曲线，无校准用线性换算。
 *
 * @param ch      ADC 通道（BAT_VOLT_CHANNEL 或 CUR_ADC_CHANNEL）
 * @param mv_out  输出毫伏，不能为 NULL
 * @return true 成功；false 读取失败（已打日志）
 */
static bool bat_adc_read_one_mv(adc_channel_t ch, int *mv_out)
{
    /* 根据通道选择对应的 ADC 单元句柄与校准句柄：
     * VBAT/CUR 走 ADC2，其它通用通道（FAN NTC）走 ADC1 */
    adc_oneshot_unit_handle_t handle = NULL;
    adc_cali_handle_t cali = NULL;
    bat_adc_select_handle(ch, &handle, &cali);

    if (handle == NULL) {
        return false;
    }

    int raw = 0;
    /*
     * adc_oneshot_read() 三个参数：
     *   - handle : ADC 单元句柄（按通道选 ADC1/ADC2）；
     *   - ch     : 要采样的通道；
     *   - &raw   : 输出，采样结果写回（12bit 时为 0~4095）。
     * 作用：把内部 MUX 切到 ch，做一次采样保持 + 逐次逼近转换，结果填进 raw。
     */
    esp_err_t ret = adc_oneshot_read(handle, ch, &raw);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ADC read failed: %d", ret);
        return false;
    }

    int mv = 0;
    /* raw → 毫伏：有校准句柄就走官方曲线修正，没有就按 3.3V/12bit 线性换算 */
    if (cali) {
        /* cali 是校准句柄（非采样句柄），负责把 raw 修正成真实电压 */
        adc_cali_raw_to_voltage(cali, raw, &mv);
    } else {
        mv = raw * 3300 / 4095;   /* 线性兜底：满量程 3.3V 对应 4095 */
    }

    *mv_out = mv;
    return true;
}

/**
 * @brief 读某个通道的电压（带软件滤波），返回伏特
 *
 * 连续采样 BAT_ADC_SAMPLE_NUM 次，每次把原始值转成毫伏，最后取平均。
 * 电压通道在首次转换前留建立时间，抵消高分压源阻抗带来的系统性偏低。
 */
static float bat_adc_read_channel_voltage(adc_channel_t ch)
{
    adc_oneshot_unit_handle_t handle = NULL;
    adc_cali_handle_t cali = NULL;
    bat_adc_select_handle(ch, &handle, &cali);
    (void)cali;
    if (handle == NULL) return 0.0f;

    if (ch == BAT_VOLT_CHANNEL) {
        esp_rom_delay_us(BAT_ADC_SETTLE_US);
    }

    int sum_mv = 0;
    for (int i = 0; i < BAT_ADC_SAMPLE_NUM; i++) {
        int mv = 0;
        if (!bat_adc_read_one_mv(ch, &mv)) {
            return 0.0f;
        }
        sum_mv += mv;
    }
    return (sum_mv / (float)BAT_ADC_SAMPLE_NUM) / 1000.0f;
}

/*==============================================================================
 * 初始化
 *============================================================================*/

/**
 * @brief ESP32 ADC 基本配置（电压通道 + 电流通道 + 校准），由 device_init() 调用一次
 *
 * 内部全部走 ESP-IDF esp_adc 驱动，本函数不直接操作 ADC 寄存器。按顺序做三件事：
 *
 *   1. adc_oneshot_new_unit() ×1
 *        新板电压、电流都在 ADC2 单元上，只创建一次 ADC2 句柄，
 *        电流通道复用电压通道句柄（s_adc_handle_cur = s_adc_handle_vbat）：
 *        - s_adc_handle_vbat = ADC2（BAT_VOLT_ADC_UNIT），电压 + 电流共用。
 *
 *   2. adc_oneshot_config_channel() ×2
 *        在同一 ADC2 单元上配置两个通道（电压 CH3 + 电流 CH6）的「衰减 + 位宽」，
 *        两通道共用同一套 chan_cfg：
 *        - chan_cfg.atten    = BAT_ADC_ATTEN（12dB）   → 输入量程约 0~3.1V；
 *        - chan_cfg.bitwidth = BAT_ADC_BITWIDTH（12bit）→ 分辨率 0~4095。
 *
 *   3. adc_cali_create_scheme_curve_fitting() ×1
 *        为 ADC2 单元创建曲线拟合校准句柄（校准按单元而非通道），电流通道复用同一句柄：
 *        读取 eFuse 出厂校准值，建立 raw→电压的校准曲线，之后每次采样由
 *        adc_cali_raw_to_voltage() 把 raw 代入曲线换算。
 *        - cali_cfg 的 unit_id/atten/bitwidth 必须与第 2 步一致，否则校准失效。
 *
 * 任一步失败即返回（不阻塞启动），此时对应句柄保持 NULL，
 * 后续读取接口据此返回 0 或走线性回退（raw*3300/4095），不会崩溃。
 *
 * 注意：本函数只创建单元/通道，不做 INA199 零点标定；标定由 bat_adc_calibrate_zero()
 * 在满足「未充电 + 电机停转」时单独调用（见 service_bat_mgr.c 的 calibrate_zero_if_idle）。
 */
void bat_adc_init(void)
{
    ESP_LOGI(TAG, "Initializing battery ADC...");

    /*
     * 1. 创建 ADC 单元句柄：
     *      新板电压、电流都在 ADC2 上，只建一个 ADC2 句柄，电流通道复用该句柄。
     *      s_adc_handle_vbat = ADC2（电池电压 GPIO14/CH3 + 电机电流 GPIO17/CH6 共用）
     */
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = BAT_VOLT_ADC_UNIT,
    };
    esp_err_t ret = adc_oneshot_new_unit(&init_cfg, &s_adc_handle_vbat);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ADC2 unit init failed: %d", ret);
        return;
    }
    s_adc_handle_cur = s_adc_handle_vbat;   /* 电流通道复用 ADC2 句柄 */

    /*
     * 2. 配置两个通道（电压 + 电流）的衰减与位宽，两通道共用同一套 chan_cfg：
     *      atten    = BAT_ADC_ATTEN（12dB）    → 输入量程约 0~3.1V（放得下分压后的 1.56V）
     *      bitwidth = BAT_ADC_BITWIDTH（12bit）→ 分辨率 0~4095
     */
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = BAT_ADC_ATTEN,
        .bitwidth = BAT_ADC_BITWIDTH,
    };

    // 2.1 配电压通道（ADC2）
    ret = adc_oneshot_config_channel(s_adc_handle_vbat, BAT_VOLT_CHANNEL, &chan_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "VBAT channel config failed: %d", ret);
        return;
    }

    // 2.2 配电流通道（ADC2，与电压共用单元）
    ret = adc_oneshot_config_channel(s_adc_handle_cur, CUR_ADC_CHANNEL, &chan_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "CUR channel config failed: %d", ret);
        return;
    }

    /*
     * 3. 创建 ADC2 单元的曲线拟合校准句柄（校准按单元而非通道，电压/电流共用）：
     *    adc_cali_create_scheme_curve_fitting() 读取 eFuse 出厂校准特征值，拟合出
     *    raw 原始值 → 真实电压(mV) 的曲线；之后每次采样由 adc_cali_raw_to_voltage()
     *    代入曲线消除芯片间差异和非线性误差。cali_cfg 的 unit_id/atten/bitwidth
     *    必须与第 2 步通道配置一致。返回非 ESP_OK（eFuse 无校准数据 / 方案不支持）
     *    时对应句柄置 NULL，后续 bat_adc_read_one_mv() 走线性回退 raw*3300/4095。
     */
    adc_cali_curve_fitting_config_t cali_cfg = {
        .atten = BAT_ADC_ATTEN,
        .bitwidth = BAT_ADC_BITWIDTH,
    };

    cali_cfg.unit_id = BAT_VOLT_ADC_UNIT;
    ret = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle_vbat);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ADC2 cali not supported, fallback to linear");
        s_cali_handle_vbat = NULL;
    }
    s_cali_handle_cur = s_cali_handle_vbat;   /* 电流通道复用 ADC2 校准句柄 */

    ESP_LOGI(TAG, "Battery ADC initialized: VBAT=CH%d, CUR=CH%d (both ADC2)",
             BAT_VOLT_CHANNEL, CUR_ADC_CHANNEL);
}

/*==============================================================================
 * INA199 零点标定
 *============================================================================*/

/**
 * @brief 标定 INA199 的输出零点（V_offset），消除运放输入失调
 *
 * 原理：INA199 输出 VOUT = I × R_shunt × Gain + V_offset。
 *   当电机无电流（I=0）时，理想 VOUT 应为 0V，但 INA199A1 输入失调最大 ±150µV，
 *   折算到输出端就是 ±7.5mV，再除以 (0.01Ω×50)=0.5 得到 ±15mA 的固定偏置。
 *   不标定的话，负载检测与堵转判定会整体带这个偏置。
 *
 * 做法：连续采 CUR 通道 64 次取均值作为 zero_v（均值化进一步压噪声），
 *   之后所有电流读数都先扣掉这个零点（见 bat_adc_get_current_a）。
 *
 * 前置条件（调用方保证，见 service_bat_mgr.c）：
 *   - 电机已停（R11 上无真实电流），否则会把负载电流当成零点；
 *   - 未在充电（充电时 INA199 输出被负向钳位到 0V，标定结果偏低）。
 *
 * @return ESP_OK 成功；ESP_ERR_INVALID_STATE ADC 未初始化；
 *         ESP_FAIL 采样失败或结果超出合理范围（被拒绝，保留未标定状态）
 */
esp_err_t bat_adc_calibrate_zero(void)
{
    if (s_adc_handle_cur == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    int sum_mv = 0;
    for (int i = 0; i < BAT_ADC_ZERO_SAMPLE_NUM; i++) {
        int mv = 0;
        if (!bat_adc_read_one_mv(CUR_ADC_CHANNEL, &mv)) {
            ESP_LOGW(TAG, "zero cal aborted: ADC read failed");
            return ESP_FAIL;
        }
        sum_mv += mv;
        esp_rom_delay_us(BAT_ADC_ZERO_SAMPLE_GAP_US);
    }

    const float zero_v  = (sum_mv / (float)BAT_ADC_ZERO_SAMPLE_NUM) / 1000.0f;
    const float offset_a = zero_v / (SHUNT_RESISTOR * INA199_GAIN);

    /*
     * 合理性校验：标定期间若电机被意外启动，R11 上会有真实电流，
     * 采到的「零点」会明显偏大。这种情况作废本次结果，保留未标定状态，
     * 由上层在下一次静置时重试——不要把污染值当成零点长期使用。
     */
    if (fabsf(offset_a) > BAT_ADC_ZERO_MAX_OFFSET_A) {
        ESP_LOGW(TAG, "INA199 zero cal rejected: %.4fV (%.0fmA) 超出合理范围，"
                      "疑似标定期间有电流，稍后重试",
                 zero_v, offset_a * 1000.0f);
        s_cur_zero_v    = 0.0f;
        s_zero_cal_done = false;
        return ESP_FAIL;
    }

    s_cur_zero_v    = zero_v;
    s_zero_cal_done = true;

    /* 等效偏置电流：INA199A1 输入失调最大 ±150µV，除以 10mΩ 即 ±15mA，
     * 因此这里打印的 mA 值在正常板上应落在 ±15mA 以内。 */
    ESP_LOGI(TAG, "INA199 zero cal: %.4fV, offset %.1fmA",
             s_cur_zero_v, offset_a * 1000.0f);
    return ESP_OK;
}

/**
 * @brief 查询 INA199 零点是否已完成标定
 * @return true 已标定（电流读数已扣零点）；false 未标定（零点按 0 处理）
 */
bool bat_adc_zero_calibrated(void)
{
    return s_zero_cal_done;
}

/*==============================================================================
 * 电压读取
 *============================================================================*/

/**
 * @brief 读电池组实际电压（伏特）
 *
 * 读回 ADC 引脚电压后乘分压比 BAT_VOLT_DIV_RATIO(16)，
 * 还原成电池组真实电压（因为 VBAT_N 经过 R66/R68 分压才接到 GPIO14）。
 */
float bat_adc_get_voltage(void)
{
    float v_adc = bat_adc_read_channel_voltage(BAT_VOLT_CHANNEL);
    return v_adc * BAT_VOLT_DIV_RATIO;
}

/*==============================================================================
 * 电流读取
 *============================================================================*/

/**
 * @brief 读电机支路电流（安培，已扣 INA199 零点，正数 = 流向电机）
 *
 * 换算链：
 *   1. 读 CUR 通道电压 vout（INA199 输出 VOUT）；
 *   2. 扣零点：vdiff = vout - s_cur_zero_v；
 *   3. 换算电流：I = vdiff / (SHUNT_RESISTOR × INA199_GAIN) = vdiff / 0.5；
 *   4. 负值/低于死区(4mA)一律归 0，压掉残余噪声。
 *
 * 注意：这是「电机支路」电流（R11 串在 VBAT_N 与 V_MOTOR 之间），
 * 是电池总放电电流三路之一（I_motor），不是总电流；总电流由电池服务内部合成。
 */
float bat_adc_get_current_a(void)
{
    float vout = bat_adc_read_channel_voltage(CUR_ADC_CHANNEL);
    s_cur_last_vout_v = vout;   /* 记录 VOUT，供上层日志/蓝牙观测 */

    /*
     * 先扣零点再换算：VOUT = I × R_shunt × Gain + V_offset
     *   I = (VOUT - V_offset) / (R_shunt × Gain)
     *
     * 历史实现直接用 VOUT/0.5 再对 <5mA 归零，只压掉了负向噪声，
     * 无法消除正向失调——INA199A1 最大 ±150µV 失调折算 ±15mA，
     * 会让负载检测与堵转判定整体带一个固定偏置。
     */
    float vdiff = vout - s_cur_zero_v;
    if (vdiff <= 0.0f) {
        /* INA199 REF 接 GND，负向无物理意义（充电电流会被钳位在 0V 附近） */
        return 0.0f;
    }

    float current = vdiff / (SHUNT_RESISTOR * INA199_GAIN);

    /* 扣零点后的残余噪声用小死区归零，阈值由 5mA 收紧到 4mA */
    if (current < BAT_ADC_CUR_DEADBAND_A) current = 0.0f;

    return current;
}

/**
 * @brief 读电机支路电流（毫安），等价于 bat_adc_get_current_a() × 1000
 */
float bat_adc_get_current_ma(void)
{
    return bat_adc_get_current_a() * 1000.0f;
}

/**
 * @brief 获取最近一次电流采样时 INA199 的输出电压 VOUT
 * @return 电压值，单位伏特；尚未采样时返回 0
 * @note  不是现采一次，而是返回 bat_adc_get_current_a() 最近一次读到的 vout，
 *        便于把原始 VOUT 与换算电流一起打印观察
 */
float bat_adc_get_current_vout(void)
{
    return s_cur_last_vout_v;
}

/*==============================================================================
 * 负载检测
 *============================================================================*/

/**
 * @brief 判断电机支路是否有负载（电流超过阈值）
 *
 * 阈值 CURRENT_THRESHOLD_A = 0.1A（定义在 00_common/common.h），
 * 用于堵转判定、负载自适应等场景的快速判断。
 * @return true 有负载；false 无负载
 */
bool bat_adc_is_load_detected(void)
{
    return bat_adc_get_current_a() > CURRENT_THRESHOLD_A;
}

/*==============================================================================
 * 通用通道（NTC 等走独立的 ADC1 单元，避免与 ADC2 的 VBAT/CUR 冲突）
 *============================================================================*/

void bat_adc_config_channel(adc_channel_t ch)
{
    adc_oneshot_unit_handle_t handle;

    if (bat_adc_is_adc2_channel(ch))
    {
        /* VBAT / CUR：沿用 ADC2 句柄 */
        if (s_adc_handle_cur == NULL)
        {
            ESP_LOGE(TAG, "config channel %d failed: ADC not initialized", ch);
            return;
        }
        handle = s_adc_handle_cur;
    }
    else
    {
        /* FAN NTC 等通用通道：走 ADC1，不能拿 ADC2 句柄配（ADC2_CH7 = GPIO18 = B_EN） */
        if (bat_adc_ntc_ensure() != ESP_OK)
        {
            ESP_LOGE(TAG, "config channel %d failed: ADC1 init failed", ch);
            return;
        }
        handle = s_adc_handle_ntc;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = BAT_ADC_ATTEN,
        .bitwidth = BAT_ADC_BITWIDTH,
    };

    esp_err_t ret = adc_oneshot_config_channel(handle, ch, &chan_cfg);
    if (ret != ESP_OK)
        ESP_LOGE(TAG, "channel %d config failed: %d", ch, ret);
}

float bat_adc_read_voltage(adc_channel_t ch)
{
    return bat_adc_read_channel_voltage(ch);
}