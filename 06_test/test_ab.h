/**
 * @file test_ab.h
 * @brief AB 循环测试模块头文件
 * @author ESP32 Team
 * @date 2024-2025
 *
 * 功能说明：
 *   从原点前进 5 秒到达 A 点
 *   再从 A 点后退 5 秒回到原点
 *   无限循环，直到收到 STOP 指令
 *
 * 使用流程：
 *   1. BLE 下发配置指令 → 配置为 TEST 模式
 *   2. BLE 下发 START 指令 → 开始循环
 *   3. BLE 下发 STOP 指令 → 停止
 */

#ifndef TEST_AB_H
#define TEST_AB_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*==============================================================================
 * 配置参数
 *============================================================================*/

/** 测试模式默认速度（PWM占空比） */
#define TEST_AB_DEFAULT_SPEED SPEED_MID

/** 单程运行时间（毫秒）：原点 → A，或 A → 原点
 *  纯时间控制，与霍尔计数无关：前进 6s、后退 6s，无限往复 */
#define TEST_AB_MOVE_MS 6000

/*==============================================================================
 * 状态枚举
 *============================================================================*/

typedef enum {
    TEST_AB_IDLE = 0, /**< 空闲状态 */
    TEST_AB_FORWARD,  /**< 前进：原点 → A */
    TEST_AB_BACKWARD, /**< 后退：A → 原点 */
    TEST_AB_STOPPING, /**< 正在停止 */
} test_ab_state_t;

/*==============================================================================
 * 公共函数声明
 *============================================================================*/

/**
 * @brief 配置为 TEST 模式（BLE 配置指令调用）
 * @param speed 电机速度（0 表示使用默认值 TEST_AB_DEFAULT_SPEED）
 * @return true=配置成功, false=配置失败
 * @note 只配置，不启动运动
 */
bool test_ab_configure(uint16_t speed);

/**
 * @brief 启动 AB 循环测试（BLE START 指令调用）
 * @return true=启动成功, false=启动失败（未配置或已在运行）
 */
bool test_ab_start(void);

/**
 * @brief 停止 AB 循环测试（BLE STOP 指令调用）
 */
void test_ab_stop(void);

/**
 * @brief 检查是否已配置为 TEST 模式
 */
bool test_ab_is_configured(void);

/**
 * @brief 检查测试是否正在运行
 */
bool test_ab_is_running(void);

/**
 * @brief 清除配置
 */
void test_ab_clear_config(void);

/**
 * @brief 获取当前状态
 */
test_ab_state_t test_ab_get_state(void);

/**
 * @brief 获取当前状态名称
 */
const char *test_ab_get_state_name(void);

/**
 * @brief 获取循环次数
 */
uint32_t test_ab_get_loop_count(void);

/**
 * @brief 获取当前配置的速度
 */
uint16_t test_ab_get_speed(void);

/**
 * @brief AB 测试主任务（在 app_main 中创建）
 */
void test_ab_task(void *arg);
/**
 * @brief 设置 TEST_AB 运行速度（运行中调速）
 * @param speed 目标速度
 */
void test_ab_set_speed(uint16_t speed);

/*==============================================================================
 * 霍尔行程测试：按霍尔脉冲数行进，用于验证霍尔功能与行程精度
 *============================================================================*/
/**
 * @brief 启动霍尔行程测试（非阻塞，到位或超时自动停）
 * @param pulses  目标脉冲数（必须 > 0）
 * @param forward true=前进 false=后退
 * @return 0=已启动，-1=参数非法或已有测试在跑
 */
int test_hall_travel_start(uint32_t pulses, bool forward);

/** @brief 立即停止霍尔行程测试 */
void test_hall_travel_stop(void);

/** @brief 是否正在跑霍尔行程测试 */
bool test_hall_travel_is_running(void);

#ifdef __cplusplus
}
#endif

#endif
/* TEST_AB_H */