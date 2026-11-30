#ifndef DEVICE_ADC_BATTERY_H
#define DEVICE_ADC_BATTERY_H

#include <stdint.h>

int adc_battery_init(void);
int adc_battery_read_voltage_mv(uint32_t *mv);

#endif
