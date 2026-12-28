/**
 * @file bsp_ws2812.h
 * @brief WS2812 灯带底层驱动接口（RMT TX）
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WS2812_LED_NUM 6   /* 灯珠数量 */

/** @brief 初始化 WS2812 RMT 通道（引脚见 board_pins.h） */
esp_err_t ws2812_init(void);

/** @brief 设置单颗灯颜色（仅写缓冲区，需调用 ws2812_refresh() 输出） */
void ws2812_set_pixel(uint32_t index, uint8_t r, uint8_t g, uint8_t b);

/** @brief 设置全部灯颜色（仅写缓冲区，需调用 ws2812_refresh() 输出） */
void ws2812_set_all(uint8_t r, uint8_t g, uint8_t b);

/** @brief 将缓冲区刷新到灯带 */
void ws2812_refresh(void);

#ifdef __cplusplus
}
#endif
