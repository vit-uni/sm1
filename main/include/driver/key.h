#pragma once
#include <stdbool.h>
#include "driver/gpio.h"

/* GPIO 定义（普中板） */
#define KEY_POWER_GPIO GPIO_NUM_18
#define KEY_LED_GPIO GPIO_NUM_45
#define KEY_RGB_GPIO GPIO_NUM_48
void key_init(void);

bool key_power_pressed(void); /* 返回：本次按下（单次触发） */
bool key_led_pressed(void);   /* 返回：本次按下（单次触发） */
bool key_rgb_pressed(void);
