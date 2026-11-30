#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdint.h>

int bsp_adc_init(void);
int bsp_adc_read_raw(int channel, uint32_t *raw);

#endif
