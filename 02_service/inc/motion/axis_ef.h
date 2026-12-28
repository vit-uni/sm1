/**
 * @file axis_ef.h
 * @brief 按摩轴「用户自设定行程」示教与往返运行（支持多条）
 *
 * 【概念】
 *   用户自设定 N = 一组 {E 点, F 点, E→F 速度, F→E 速度}
 *   最多 AXIS_EF_MAX_ROUTES 组，全部存 NVS，掉电不丢。
 *
 * 【启动方式一：旧指令 0x0201（推荐，APP 不用改）】
 *   1) 0x0200 SET_CONFIG 下发 mode_id = EF_MODE_BASE + N  → 选中第 N 条行程
 *      （EF_MODE_BASE = 0x80，即 0x81 = 用户自设定 1，0x88 = 用户自设定 8）
 *   2) 0x0201 START  → 启动当前选中的行程
 *   3) 0x0202 STOP   → 停止
 *   若 mode_id 是 1~17，仍然启动原有的预设模式，互不影响。
 *
 * 【启动方式二：专用指令】
 *   0x0503 直接带行程编号启动，不必先 SET_CONFIG。
 *
 * 【位置基准】
 *   无编码器/限位，霍尔未装磁铁，位置用时间积分估算：
 *       pos += PWM × Δt / 100     前进为正
 *   PWM=900 时 1 秒 ≈ 9000 单位，int32 可覆盖约 66 小时。
 *   仅为内部量，APP 只做回显。
 *   注意：只要 PWM>0 就会累加，电机没真转（驱动板没电）时位置也会变，
 *        所以示教前务必确认电机确实在动。
 *   装磁铁后只需替换 pos_update()，接口与协议不变。
 */

#ifndef AXIS_EF_H
#define AXIS_EF_H

#include "common.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==============================================================================
 * 行程编号
 *============================================================================*/
#define AXIS_EF_MAX_ROUTES   8     /* 最多支持 8 条用户自设定行程 */
#define AXIS_EF_MODE_BASE    0x80  /* SET_CONFIG 里表示用户行程的 mode_id 基址 */
#define AXIS_EF_INDEX_ALL    0     /* clear 接口用：0 表示全部 */

/* 编号是否落在用户自设定区间 */
#define AXIS_EF_IS_USER_MODE(mode_id) \
    ((mode_id) >= (AXIS_EF_MODE_BASE + 1) && (mode_id) <= (AXIS_EF_MODE_BASE + AXIS_EF_MAX_ROUTES))

/*==============================================================================
 * 返回值 / 错误码（协议原样回传给 APP）
 *============================================================================*/
#define AXIS_EF_OK              0   /* 成功 */
#define AXIS_EF_ERR_NOT_TAUGHT  1   /* E 或 F 尚未示教 */
#define AXIS_EF_ERR_TOO_CLOSE   2   /* E、F 两点距离过小 */
#define AXIS_EF_ERR_PARAM       3   /* 参数非法（编号越界 / 速度档位错误） */

/*==============================================================================
 * 生命周期
 *============================================================================*/
/** @brief 初始化：从 NVS 读回所有行程，启动积分/往返任务（须在 nvs_flash_init 之后） */
void axis_ef_init(void);

/*==============================================================================
 * 示教（idx 从 1 开始）
 * 示教属高位指令：会先中断正在进行的往返
 *============================================================================*/
int axis_ef_teach_e(uint8_t idx);
int axis_ef_teach_f(uint8_t idx);

/** @brief 清除行程：idx=0 清除全部，否则清除指定编号 */
void axis_ef_clear(uint8_t idx);

/*==============================================================================
 * 往返运行
 *============================================================================*/
/**
 * @brief 启动第 idx 条行程的往返（E→F→E…，端点停顿 300ms）
 * @return AXIS_EF_OK / ERR_NOT_TAUGHT / ERR_TOO_CLOSE / ERR_PARAM
 * @note 未显式设速时以低速 500 起步（上次停车已把速度复位），启动前设速有效
 */
int axis_ef_start(uint8_t idx);

/** @brief 立即停止：仅停转，不回端点、不记点 */
void axis_ef_stop(void);

bool axis_ef_is_running(void);

/** @brief 当前正在跑（或最后跑过）的行程编号，0=无 */
uint8_t axis_ef_get_active_index(void);

/*==============================================================================
 * 速度（全局，不绑定行程）
 *
 * 速度只有一份，所有行程共用：
 *   - 默认低速 500：每次 axis_ef_stop() 都会把速度复位成低速，不写 NVS
 *   - 开始前发指令设好，就按这个速度跑
 *   - 运行中随时再发，下一个 20ms 周期立即生效，不需要停车
 *   - 只对本次运行有效，停车/掉电后回到低速
 *============================================================================*/
/**
 * @brief 直接指定两向 PWM 值
 * @param speed_fe 传 0 表示与 speed_ef 相同
 * @return AXIS_EF_OK / AXIS_EF_ERR_PARAM（只接受 500/700/900）
 * @note 只影响本次运行，停车/掉电后回到低速
 */
int axis_ef_set_speed(uint16_t speed_ef, uint16_t speed_fe);

/**
 * @brief 按档位设置速度（推荐给 APP 用）
 * @param level 0=低(500) 1=中(700) 2=高(900)，两向同速
 * @return AXIS_EF_OK / AXIS_EF_ERR_PARAM
 * @note 运行中调用立即生效
 */
int axis_ef_set_speed_level(uint8_t level);

uint16_t axis_ef_get_speed_ef(void);
uint16_t axis_ef_get_speed_fe(void);

/** @brief 当前速度档位 0/1/2，非标准值时返回 0xFF */
uint8_t axis_ef_get_speed_level(void);

/*==============================================================================
 * 状态查询
 *============================================================================*/
/** @brief 当前位置（全局，与行程编号无关） */
int32_t axis_ef_get_pos(void);

int32_t axis_ef_get_point_e(uint8_t idx);
int32_t axis_ef_get_point_f(uint8_t idx);
bool axis_ef_is_e_taught(uint8_t idx);
bool axis_ef_is_f_taught(uint8_t idx);

/** @brief bit0=E已示教 bit1=F已示教 bit2=该行程正在往返 */
uint8_t axis_ef_get_flags(uint8_t idx);

/*==============================================================================
 * 记忆区间（Memory Zone）
 *
 * 与 E/F 用户行程共用同一份位置积分、NVS、保护检测和 20ms 任务，
 * 只是区间起止点与速度档位单独存 NVS（命名空间 "memzone"，key "cfg"）。
 * 点动由现有点动功能负责，本模块只负责：标记起终点 → 确认保存 → 自动往复。
 * 启动/停止复用 0x0201 START / 0x0202 STOP。
 *============================================================================*/
typedef enum {
    AXIS_EF_ZONE_IDLE = 0,    /* 空闲：无往复运行（区间保留） */
    AXIS_EF_ZONE_SETTING,     /* 设定中：已标记起点/终点，等待确认保存 */
    AXIS_EF_ZONE_RUNNING,     /* 自动往复运行中 */
} axis_ef_zone_state_t;

/* 记忆区间错误码（协议原样回传） */
#define AXIS_EF_ZONE_OK             0 /* 成功 */
#define AXIS_EF_ZONE_ERR_PARAM      1 /* 参数非法（档位等） */
#define AXIS_EF_ZONE_ERR_STATE      2 /* 当前状态不允许 */
#define AXIS_EF_ZONE_ERR_TOO_SHORT  3 /* 区间过短（起终点间距不足） */
#define AXIS_EF_ZONE_ERR_NOT_MARKED 4 /* 起点/终点未标记 */
#define AXIS_EF_ZONE_ERR_NO_ZONE    5 /* 尚未保存区间 */
#define AXIS_EF_ZONE_ERR_PROTECT    6 /* 电池/过流保护中，禁止动作 */

/* 起点/终点最小有效间距（虚拟位置单位，约 0.22s @ 900） */
#define AXIS_EF_ZONE_MIN_TRAVEL 2000

/** @brief 标记起点（取当前位置；标记前先停掉当前运动） */
int axis_ef_zone_mark_start(void);

/** @brief 标记终点（取当前位置；与标记起点是两条独立指令） */
int axis_ef_zone_mark_end(void);

/**
 * @brief 确认保存区间并立即切换自动往复（覆盖旧区间）
 * @return AXIS_EF_ZONE_OK / ERR_NOT_MARKED / ERR_TOO_SHORT / ERR_PROTECT
 * @note 区间过短不保存、不改旧区间；成功后停掉其它运动模块并开始往复
 */
int axis_ef_zone_confirm(void);

/** @brief 丢弃本次标记（不保存），保留原已保存区间；随时可调 */
int axis_ef_zone_cancel(void);

/** @brief 启动已保存区间自动往复（从当前位置先走向较近边界） */
int axis_ef_zone_start(void);

/** @brief 停止往复（区间保留，可再次 axis_ef_zone_start()） */
void axis_ef_zone_stop(void);

/** @brief 清除已保存区间（同时停止往复并清空待保存标记） */
int axis_ef_zone_clear(void);

/** @brief 设置速度档位 0=低 1=中 2=高（随区间持久化，往复中立即生效） */
int axis_ef_zone_set_speed_level(uint8_t level);

bool axis_ef_zone_is_setting(void);
bool axis_ef_zone_is_running(void);
bool axis_ef_zone_has_zone(void);

#ifdef __cplusplus
}
#endif

#endif /* AXIS_EF_H */
