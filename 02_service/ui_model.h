#ifndef SERVICE_UI_MODEL_H
#define SERVICE_UI_MODEL_H

#include <stdint.h>

/*
 * UI 数据模型：LVGL 只读取/订阅此模型，不直接访问驱动。
 */
void ui_model_init(void);
void ui_model_set_soc(uint8_t soc);
void ui_model_set_motor_speed(uint8_t percent);

#endif
