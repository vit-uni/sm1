/**
 * @file adc.h
 * @brief 电流检测头文件
 */

#ifndef ADC_H
#define ADC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    void adc_init(void);
    float adc_get_current_a(void);
    bool adc_is_load_detected(void);
    int adc_get_raw(void);

#ifdef __cplusplus
}
#endif

#endif /* ADC_H */