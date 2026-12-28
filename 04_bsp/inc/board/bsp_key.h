/**
 * @file bsp_key.h
 * @brief 电源按键接口
 */

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化按键 GPIO（上拉输入） */
void key_init(void);

/** @brief 读取当前电平：0=按下，1=松开 */
int key_power_level(void);

#ifdef __cplusplus
}
#endif
