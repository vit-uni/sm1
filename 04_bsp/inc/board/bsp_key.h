#pragma once
#include <stdbool.h>
#include "driver/gpio.h"

/* GPIO 定义：唯一按键 */
// 新 电源按键
 #define KEY_POWER_GPIO GPIO_NUM_36
// 旧 电源按键
// #define KEY_POWER_GPIO GPIO_NUM_18

void key_init(void);

bool key_power_pressed(void); /* 返回：本次按下（单次触发） */
int  key_power_level(void);   /* 返回当前电平：0=按下，1=松开 */
