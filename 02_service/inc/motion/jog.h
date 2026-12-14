/**
 * @file jog.h
 * @brief 距离点动：按虚拟位置走固定距离，支持单向与持续往返
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 距离档位：0=10cm 1=15cm 2=20cm 3=30cm */
#define JOG_DIST_NUM 4

/**
 * @brief 设置默认点动距离（掉电不保存，上电默认 0 = 10cm）
 * @param dist_code 0/1/2/3 = 10/15/20/30 cm
 * @return 0=成功，-1=档位非法
 */
int jog_set_default_dist(uint8_t dist_code);

/** @brief 当前默认档位 0/1/2/3 */
uint8_t jog_get_default_dist(void);

/** @brief 当前默认距离（cm） */
uint8_t jog_get_default_cm(void);

/**
 * @brief 单向点动固定距离（非阻塞，到位自动停）
 * @param forward true=前进 false=后退
 * @param dist_code 0/1/2/3 = 10/15/20/30 cm
 * @return 0=已启动，-1=档位非法
 * @note 调用前请自行停掉 TEST_AB / 预设模式 / EF 往返，避免抢 PWM
 */
int jog_move_distance(bool forward, uint8_t dist_code);

/**
 * @brief 持续往返点动：前进 dist → 停 300ms → 后退 dist → 停 300ms → 前进…
 * @param dist_code 0/1/2/3 = 10/15/20/30 cm
 * @return 0=已启动，-1=档位非法
 * @note 不会自己停，必须调用 jog_stop()（按键短按或 0x02FF）
 */
int jog_round_trip(uint8_t dist_code);

/** @brief 立即停止点动 */
void jog_stop(void);

/** @brief 是否正在点动 */
bool jog_is_active(void);

#ifdef __cplusplus
}
#endif
