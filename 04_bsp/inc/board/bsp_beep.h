#ifndef BSP_BEEP_H
#define BSP_BEEP_H

#include <stdint.h>
#include "driver/gpio.h"
#include "driver/ledc.h"

#define BEEP_GPIO GPIO_NUM_9

#define BEEP_LEDC_TIMER LEDC_TIMER_1
#define BEEP_LEDC_CHANNEL LEDC_CHANNEL_1
#define BEEP_LEDC_MODE LEDC_LOW_SPEED_MODE
#define BEEP_LEDC_DUTY_RES LEDC_TIMER_10_BIT

#define BEEP_DUTY_50PCT 800

void beep_init(void);
void beep_deinit(void);
void beep_tone(double freq, int duration_ms);
void beep_play_twinkle(void);
void beep_play_poweroff(void);
void beep_play_boot(void);      /* 开机提示音：短促“嘀嘀嘀嘀嘀嘀” */
void beep_on(uint32_t freq);    /* 长响（非阻塞，直到 beep_off） */
void beep_off(void);            /* 停止长响 */

#endif /* BSP_BEEP_H */