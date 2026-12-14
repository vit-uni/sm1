/**
 * @file service_motion_mode.h
 * @brief 运动模式控制头文件
 */

#ifndef SERVICE_MOTION_MODE_H
#define SERVICE_MOTION_MODE_H

#include <stdbool.h>
#include <stdint.h>
#include "common.h"
#ifdef __cplusplus
extern "C"
{
#endif

    /*==============================================================================
     * 数据结构定义
     *============================================================================*/

    /**
     * @brief 运动模式步骤参数
     * @note origin_to_a 和 origin_to_b 存储的是霍尔脉冲数，不是 cm!
     */
    typedef struct
    {
        uint8_t step;           /**< 步骤编号 (从1开始) */
        uint32_t origin_to_a;   /**< 正程脉冲数 (hw=6脉冲/圈时精度只有2.3cm) */
        uint32_t origin_to_b;   /**< 反程脉冲数 */
        uint16_t duration_sec;  /**< 持续时间 (秒) */
        uint16_t default_speed; /**< 默认速度 (130/236/360) */
    } mode_step_t;

    /**
     * @brief 运动模式参数
     */
    typedef struct
    {
        uint8_t mode_id;          /**< 模式ID */
        const char *name;         /**< 模式名称 */
        const mode_step_t *steps; /**< 步骤数组 */
        uint8_t step_count;       /**< 步骤数量 */
    } motion_mode_t;

    /**
     * @brief 运动配置结构 (用于BLE命令)
     */
    typedef struct
    {
        uint8_t mode_id;    /**< 模式ID */
        uint8_t step_index; /**< 步骤索引 (255=全部) */
        uint16_t speed;     /**< 速度值 */
        bool is_configured; /**< 是否已配置 */
    } motion_config_t;

    /*==============================================================================
     * 所有模式声明 (17种)
     *============================================================================*/
    extern const motion_mode_t mode_running;
    extern const motion_mode_t mode_standing;
    extern const motion_mode_t mode_climbing;
    extern const motion_mode_t mode_sitting;
    extern const motion_mode_t mode_back_training;
    extern const motion_mode_t mode_leg_training;
    extern const motion_mode_t mode_glute_training;
    extern const motion_mode_t mode_cycling;
    extern const motion_mode_t mode_butterfly;
    extern const motion_mode_t mode_breaststroke;
    extern const motion_mode_t mode_backstroke;
    extern const motion_mode_t mode_freestyle;
    extern const motion_mode_t mode_tennis;
    extern const motion_mode_t mode_golf;
    extern const motion_mode_t mode_table_tennis;
    extern const motion_mode_t mode_skiing;
    extern const motion_mode_t mode_volleyball;

    /*==============================================================================
     * 公共函数声明
     *============================================================================*/

    const motion_mode_t *motion_mode_get(uint8_t mode_id);

    bool motion_mode_start_step(uint8_t mode_id, uint8_t step_index, uint16_t speed);
    bool motion_mode_start_full(uint8_t mode_id, uint16_t speed);
    void motion_mode_stop(void);
    bool motion_mode_is_active(void);
    const char *motion_mode_get_current_name(void);
    uint8_t motion_mode_get_count(void);
    const char *motion_mode_get_name(uint16_t mode_id);

    bool motion_mode_set_running_speed(uint16_t speed);
    void motion_mode_set_current_speed(uint16_t speed);

    /*==============================================================================
     * BLE配置接口
     *============================================================================*/
    bool motion_mode_set_config(uint8_t mode_id, uint8_t step_index, uint16_t speed);
    bool motion_mode_start_configured(void);
    const motion_config_t *motion_mode_get_config(void);
    void motion_mode_clear_config(void);
    uint8_t motion_mode_get_step_count(uint8_t mode_id);

#ifdef __cplusplus
}
#endif

#endif /* SERVICE_MOTION_MODE_H */