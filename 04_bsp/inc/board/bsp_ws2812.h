#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C"
{
#endif

/* ========== 用户配置 ========== */
// 新 
#define WS2812_GPIO GPIO_NUM_39
// 旧
// #define WS2812_GPIO GPIO_NUM_17
#define WS2812_LED_NUM 6 // 你接了 6 颗灯

    /* ========== 产品状态枚举 ========== */
    typedef enum
    {
        WS2812_STATE_NORMAL = 0, // 普通状态：蓝绿色，格数=电量
        WS2812_STATE_CHARGING,   // 充电状态：天蓝色，第1颗闪烁
        WS2812_STATE_FULL,       // 充满状态：天蓝色，第1颗常亮
        WS2812_STATE_ERROR,      // 异常/没电：红色
    } ws2812_state_t;

    /* ========== 初始化 / 反初始化 ========== */
    esp_err_t ws2812_init(void);
    void ws2812_deinit(void);

    /* ========== 底层控制（一般不用直接调） ========== */
    void ws2812_set_pixel(uint32_t index, uint8_t r, uint8_t g, uint8_t b);
    void ws2812_set_all(uint8_t r, uint8_t g, uint8_t b);
    void ws2812_refresh(void);
    void ws2812_clear(void);
    void ws2812_set_brightness(uint8_t percent); // 0~100

    /* ========== 四种状态显示（核心接口） ========== */
    /* 普通状态：蓝绿色，level = 电量等级 1~6 */
    void ws2812_show_normal(uint8_t level);

    /* 充电状态：天蓝色，只亮第1颗，闪烁一次 */
    void ws2812_show_charging(void);

    /* 充满状态：天蓝色，第1颗常亮 */
    void ws2812_show_full(void);

    /* 异常状态：红色，全亮 */
    void ws2812_show_error(void);

    /* ========== 统一入口：一个函数搞定四种状态 ========== */
    /* level 只在 STATE_NORMAL 时有效，范围 1~6 */
    void ws2812_show_state(ws2812_state_t state, uint8_t level);

#ifdef __cplusplus
}
#endif