/**
 * @file bsp_beep.h
 * @brief 蜂鸣器接口
 */

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化蜂鸣器（当前 BEEP_ENABLE=0 静音，仅打日志） */
void beep_init(void);

/** @brief 开机提示音：短促“嘀嘀嘀嘀嘀嘀” */
void beep_play_boot(void);

/** @brief 停止长响 */
void beep_off(void);

#ifdef __cplusplus
}
#endif
