/**
 * @file adc.c
 * @brief 电流检测实现 - 使用新版 ESP-IDF ADC API
 */

#include "adc.h"
#include "common.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"

#undef TAG
#define TAG "ADC"

/*==============================================================================
 * 硬件配置
 *============================================================================*/
#define ADC_UNIT ADC_UNIT_1
#define ADC_CHANNEL ADC_CHANNEL_0 // GPIO0
#define ADC_ATTEN ADC_ATTEN_DB_12 // 0-3.6V 量程
#define ADC_BITWIDTH ADC_BITWIDTH_12

/*==============================================================================
 * 电流采样参数 (根据实际硬件调整)
 *============================================================================*/
#define SHUNT_RESISTOR 0.01f // 采样电阻 (Ω)
#define AMP_GAIN 50.0f       // 运放增益
#define ADC_SAMPLE_NUM 8     // 软件滤波采样次数

/*==============================================================================
 * 静态变量
 *============================================================================*/
static adc_oneshot_unit_handle_t adc_handle = NULL;

/*==============================================================================
 * 私有函数
 *============================================================================*/

/**
 * @brief 读取 ADC 原始值 (带软件滤波)
 */
static int adc_read_filtered(void)
{
    if (adc_handle == NULL)
    {
        return 0;
    }

    int sum = 0;
    for (int i = 0; i < ADC_SAMPLE_NUM; i++)
    {
        int raw = 0;
        esp_err_t ret = adc_oneshot_read(adc_handle, ADC_CHANNEL, &raw);
        if (ret != ESP_OK)
        {
            ESP_LOGW(TAG, "ADC read failed: %d", ret);
            return 0;
        }
        sum += raw;
    }
    return sum / ADC_SAMPLE_NUM;
}

/*==============================================================================
 * 公共函数
 *============================================================================*/

void adc_init(void)
{
    ESP_LOGI(TAG, "Initializing ADC...");

    // 1. 创建 ADC oneshot 实例
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = ADC_UNIT,
    };
    esp_err_t ret = adc_oneshot_new_unit(&init_cfg, &adc_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "ADC oneshot init failed: %d", ret);
        return;
    }

    // 2. 配置 ADC 通道
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    ret = adc_oneshot_config_channel(adc_handle, ADC_CHANNEL, &chan_cfg);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "ADC channel config failed: %d", ret);
        return;
    }

    ESP_LOGI(TAG, "ADC initialized on channel %d", ADC_CHANNEL);
}

int adc_get_raw(void)
{
    if (adc_handle == NULL)
    {
        ESP_LOGW(TAG, "ADC not initialized");
        return 0;
    }

    int raw = 0;
    esp_err_t ret = adc_oneshot_read(adc_handle, ADC_CHANNEL, &raw);
    if (ret != ESP_OK)
    {
        ESP_LOGW(TAG, "ADC read failed: %d", ret);
        return 0;
    }
    return raw;
}

float adc_get_current_a(void)
{
    int raw = adc_read_filtered();

    // 如果 ADC 未初始化
    if (adc_handle == NULL)
    {
        return 0.0f;
    }

    // ADC 量程: 0-4095 对应 0-3.3V
    float voltage = ((float)raw / 4095.0f) * 3.3f;

    // 计算电流: I = V / (R * Gain)
    float current = voltage / (SHUNT_RESISTOR * AMP_GAIN);

    // 去除噪声: 小于 0.005A 视为 0
    if (current < 0.005f)
    {
        current = 0.0f;
    }

    return current;
}

bool adc_is_load_detected(void)
{
    float current = adc_get_current_a();
    return current > CURRENT_THRESHOLD_A;
}