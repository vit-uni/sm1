#ifndef BSP_LEDC_H
#define BSP_LEDC_H

#include <stdint.h>

int bsp_ledc_init(void);
int bsp_ledc_set_duty(int channel, uint32_t duty);

#endif
