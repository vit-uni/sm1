#ifndef BEEP_H
#define BEEP_H

#include "driver/gpio.h"
#include "driver/ledc.h"

#define BEEP_GPIO       GPIO_NUM_39

#define BEEP_LEDC_TIMER      LEDC_TIMER_1
#define BEEP_LEDC_CHANNEL    LEDC_CHANNEL_1
#define BEEP_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define BEEP_LEDC_DUTY_RES   LEDC_TIMER_10_BIT

#define BEEP_DUTY_50PCT      800

void beep_init(void);
void beep_deinit(void);
void beep_tone(double freq, int duration_ms);
void beep_play_twinkle(void);
void beep_play_poweroff(void);

#endif /* BEEP_H */