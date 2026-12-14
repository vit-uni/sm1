/**
 * @file bsp_bat_adc.c
 * @brief 电池 ADC 采集实现：电池电压（GPIO2）+ 放电电流（GPIO1）
 *
 * 硬件说明：
 *   电池电压：VBAT_N 经 R66(800K)/R68(39K) 分压 → V_BAT → GPIO2
 *   放电电流：INA199A1 输出 VOUT → GPIO1
 *             INA199 增益 50，采样电阻 R11 = 10mΩ
 */

#include "bsp_bat_adc.h"
#include "common.h"
#include "bsp_bat_hw.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#undef TAG
#define TAG "BAT_ADC"

/*==============================================================================
 * 硬件配置（单元/通道/分压比/INA199 参数见 bsp_bat_hw.h）
 *============================================================================*/
#define BAT_ADC_ATTEN       ADC_ATTEN_DB_12      /* 0~3.3V 量程 */
#define BAT_ADC_BITWIDTH    ADC_BITWIDTH_12

/* 软件滤波采样次数 */
#define BAT_ADC_SAMPLE_NUM  8

/*==============================================================================
 * 静态变量
 *============================================================================*/
static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t         s_cali_handle = NULL;

/*==============================================================================
 * 私有函数
 *============================================================================*/

/**
 * @brief 读某个通道的电压（带软件滤波），返回伏特
 *
 * 连续采样 BAT_ADC_SAMPLE_NUM 次，每次把原始值转成毫伏，最后取平均
 */
static float bat_adc_read_channel_voltage(adc_channel_t ch)
{
    if (s_adc_handle == NULL) return 0.0f;

    int sum_mv = 0;
    for (int i = 0; i < BAT_ADC_SAMPLE_NUM; i++) {
        int raw = 0, mv = 0;
        esp_err_t ret = adc_oneshot_read(s_adc_handle, ch, &raw);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "ADC read failed: %d", ret);
            return 0.0f;
        }
        /* 有校准就用官方曲线，没有就线性换算 */
        if (s_cali_handle) {
            adc_cali_raw_to_voltage(s_cali_handle, raw, &mv);
        } else {
            mv = raw * 3300 / 4095;
        }
        sum_mv += mv;
    }
    return (sum_mv / (float)BAT_ADC_SAMPLE_NUM) / 1000.0f;
}

/*==============================================================================
 * 初始化
 *============================================================================*/

void bat_adc_init(void)
{
    ESP_LOGI(TAG, "Initializing battery ADC...");

    /* 1. 创建 ADC1 单元 */
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = BAT_ADC_UNIT,
    };
    esp_err_t ret = adc_oneshot_new_unit(&init_cfg, &s_adc_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ADC oneshot init failed: %d", ret);
        return;
    }

    /* 2. 配置两个通道（电压 + 电流）*/
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = BAT_ADC_ATTEN,
        .bitwidth = BAT_ADC_BITWIDTH,
    };

    ret = adc_oneshot_config_channel(s_adc_handle, BAT_VOLT_CHANNEL, &chan_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "VBAT channel config failed: %d", ret);
        return;
    }

    ret = adc_oneshot_config_channel(s_adc_handle, CUR_ADC_CHANNEL, &chan_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "CUR channel config failed: %d", ret);
        return;
    }

    /* 3. 创建曲线拟合校准（精度最高）*/
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = BAT_ADC_UNIT,
        .atten = BAT_ADC_ATTEN,
        .bitwidth = BAT_ADC_BITWIDTH,
    };
    ret = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ADC cali not supported, fallback to linear");
        s_cali_handle = NULL;
    }

    ESP_LOGI(TAG, "Battery ADC initialized: VBAT=CH%d, CUR=CH%d",
             BAT_VOLT_CHANNEL, CUR_ADC_CHANNEL);
}

/*==============================================================================
 * 电压读取
 *============================================================================*/

float bat_adc_get_voltage(void)
{
    float v_adc = bat_adc_read_channel_voltage(BAT_VOLT_CHANNEL);
    return v_adc * BAT_VOLT_DIV_RATIO;
}

float bat_adc_get_voltage_raw(void)
{
    return bat_adc_read_channel_voltage(BAT_VOLT_CHANNEL);
}

/*==============================================================================
 * 电流读取
 *============================================================================*/

float bat_adc_get_current_a(void)
{
    float vout = bat_adc_read_channel_voltage(CUR_ADC_CHANNEL);

    /* INA199 输出公式：VOUT = I × R_shunt × Gain
     * 所以 I = VOUT / (R_shunt × Gain) */
    float current = vout / (SHUNT_RESISTOR * INA199_GAIN);

    /* 小于 5mA 视为 0，去噪声 */
    if (current < 0.005f) current = 0.0f;

    return current;
}

float bat_adc_get_current_ma(void)
{
    return bat_adc_get_current_a() * 1000.0f;
}

/*==============================================================================
 * 负载检测
 *============================================================================*/

bool bat_adc_is_load_detected(void)
{
    return bat_adc_get_current_a() > CURRENT_THRESHOLD_A;
}

/*==============================================================================
 * 原始值读取（调试用）
 *============================================================================*/

int bat_adc_get_voltage_raw_val(void)
{
    if (s_adc_handle == NULL) return 0;
    int raw = 0;
    adc_oneshot_read(s_adc_handle, BAT_VOLT_CHANNEL, &raw);
    return raw;
}

int bat_adc_get_current_raw_val(void)
{
    if (s_adc_handle == NULL) return 0;
    int raw = 0;
    adc_oneshot_read(s_adc_handle, CUR_ADC_CHANNEL, &raw);
    return raw;
}

/*==============================================================================
 * 通用通道（NTC 等复用同一个 ADC1 单元，避免重复 adc_oneshot_new_unit 冲突）
 *============================================================================*/

void bat_adc_config_channel(adc_channel_t ch)
{
    if (s_adc_handle == NULL)
    {
        ESP_LOGE(TAG, "config channel %d failed: ADC not initialized", ch);
        return;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = BAT_ADC_ATTEN,
        .bitwidth = BAT_ADC_BITWIDTH,
    };

    esp_err_t ret = adc_oneshot_config_channel(s_adc_handle, ch, &chan_cfg);
    if (ret != ESP_OK)
        ESP_LOGE(TAG, "channel %d config failed: %d", ch, ret);
}

float bat_adc_read_voltage(adc_channel_t ch)
{
    return bat_adc_read_channel_voltage(ch);
}