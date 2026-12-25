/**
 * @file service_bat_soc.c
 * @brief SOC 估算：OCV 查表 + 库仑积分 + 静置校准
 *
 * 【职责边界】
 *   本文件只做「电量怎么算」，不读寄存器、不碰 I2C、不做保护判断。
 *   输入是上层（service_bat_mgr）每秒送来的两路电流与电压，输出是 0~100%。
 *
 * 【算法结构（对应《2.1、电池管理数据采样分析》）】
 *   1) 主链路：库仑积分
 *        SOC(t) = SOC0 + (1/Qn) * ∫ (η_ch * I_chg - I_dis) dt
 *      充电电流只有 IP2366 的 IBAT 能测（INA199 REF 接 GND，只覆盖放电方向），
 *      所以 I_chg 由上层传入，本层不做方向猜测。
 *   2) 校正链路：静置 OCV 校准
 *      仅当 I_chg 与 I_dis 都小于 SOC_OCV_IDLE_MA 时才认为端电压≈OCV，
 *      用电压查表值对积分值做小幅融合（SOC_OCV_BLEND）。
 *      有载时严禁反查：极化电压会让查表值严重偏离真实 SOC。
 *   3) 异常保护：单次积分时间片超过 SOC_MAX_DT_S 直接丢弃该段，
 *      避免任务被长时间挂起后补积分造成 SOC 跳变。
 */

#include "service_bat_mgr.h"

#include <math.h>
#include <stddef.h>

#include "esp_log.h"
#include "esp_timer.h"

#include "bsp_bat_adc.h"
#include "bsp_bat_hw.h"

#undef TAG
#define TAG "BAT_SOC"

/*==============================================================================
 * OCV-SOC 表
 *============================================================================*/

typedef struct {
    float voltage;  /* 电池组电压，V */
    float soc;      /* 对应 SOC，%   */
} ocv_point_t;

/*
 * 【来源】沿用原实现的 11 个分段点（19.2V/0% ~ 24.9V/100%，每 0.6V 一档），
 *         只把「≥阈值直接给整档」改成两点线性插值，消除 SOC 每次跳变 10% 的台阶。
 * 【表尾修正】充满电压由 4.2V/节（25.2V）改为电池标签 4.15V/节（24.9V），
 *         故表尾 100% 点由 25.0V 下调到 24.9V，其余端点暂不变。
 * 【替换方式】整包静置 OCV 实测数据到手后，直接改这张表即可（表尾 24.6~24.9V
 *         一段的斜率尤其要按实测满充静置电压重标），其余代码无需改动。
 * 【低端】19.2V（3.2V/cell）定义为 0%，低于该值不再外推；
 *         18.0V 的欠压保护由 service_bat_mgr 的 VBAT_UV_LIMIT 独立判定，不依赖本表。
 */
static const ocv_point_t s_ocv_table[] = {
    {19.20f,   0.0f},
    {19.80f,  10.0f},
    {20.40f,  20.0f},
    {21.00f,  30.0f},
    {21.60f,  40.0f},
    {22.20f,  50.0f},
    {22.80f,  60.0f},
    {23.40f,  70.0f},
    {24.00f,  80.0f},
    {24.60f,  90.0f},
    {24.90f, 100.0f},
};

#define OCV_TABLE_SIZE (sizeof(s_ocv_table) / sizeof(s_ocv_table[0]))

/*==============================================================================
 * 状态
 *============================================================================*/

static float   s_soc     = 100.0f;  /* 当前 SOC，% */
static int64_t s_last_us = 0;       /* 上次积分时刻（微秒），0 表示尚未建立时间基准 */

/*==============================================================================
 * 电压 → SOC
 *============================================================================*/

/**
 * @brief 电池组电压 → SOC（带小数，两点线性插值）
 *
 * 用 s_ocv_table 的 11 个分段点做线性插值，把静置端电压映射成 0~100% 的 SOC。
 * 仅「静置」时端电压才近似等于 OCV；有载时严禁用本函数反查（极化电压会让
 * 查表值严重偏离真实 SOC），此时应走库仑积分。
 *
 * @param vpack 电池组电压（V），已乘分压比还原后的真实电压
 * @return SOC 百分比（0.0f ~ 100.0f）
 *         - 输入非法（NaN/Inf）返回 0.0f；
 *         - 低于表首电压 19.2V 返回 0.0f；
 *         - 高于表尾电压 24.9V 返回 100.0f（不再外推）。
 * @note 表内电压严格单调递增，插值区间 hi.voltage > lo.voltage，无除零风险。
 */
float voltage_to_soc_f(float vpack)
{
    /* 非法输入（NaN/Inf）按 0% 处理，避免污染 SOC */
    if (!isfinite(vpack)) {
        return 0.0f;
    }
    /* 低于表首 19.2V：表外低端直接按 0%（欠压保护由 bat_mgr 的 VBAT_UV_LIMIT 单独判定）*/
    if (vpack <= s_ocv_table[0].voltage) {
        return 0.0f;
    }
    /* 高于表尾 24.9V：表外高端直接按 100%（不再外推）*/
    if (vpack >= s_ocv_table[OCV_TABLE_SIZE - 1].voltage) {
        return 100.0f;
    }

    /* 落在表内：遍历找到 vpack 所在的 [i-1, i] 区间，做两点线性插值 */
    for (size_t i = 1; i < OCV_TABLE_SIZE; i++) {
        if (vpack <= s_ocv_table[i].voltage) {
            const ocv_point_t *lo = &s_ocv_table[i - 1];  /* 区间左端点 */
            const ocv_point_t *hi = &s_ocv_table[i];      /* 区间右端点 */
            /* hi->voltage 恒大于 lo->voltage（表内单调递增），无除零风险 */
            const float k = (vpack - lo->voltage) / (hi->voltage - lo->voltage); /* 0~1 的插值位置 */
            return lo->soc + k * (hi->soc - lo->soc);      /* 线性插值出 SOC */
        }
    }

    return 100.0f;  /* 理论到不了（表尾已在上面外推分支返回），兜底 */
}

/**
 * @brief 电池组电压 → SOC（整数，四舍五入），对外上报用
 *
 * 等价于 lroundf(voltage_to_soc_f(vpack))。
 *
 * @param vpack 电池组电压（V）
 * @return 四舍五入后的整数 SOC（0~100）
 */
int voltage_to_soc(float vpack)
{
    return (int)lroundf(voltage_to_soc_f(vpack));  /* 四舍五入成整数 */
}

/*==============================================================================
 * 库仑积分
 *============================================================================*/

/**
 * @brief 库仑积分主入口（双路电流输入），由 service_bat_mgr 每秒调用一次
 *
 * 主链路积分公式：
 *     SOC(t) = SOC0 + (1/Qn) * ∫ (η_ch * I_chg - I_dis) dt
 *  即 net_ma = BAT_CHG_EFFICIENCY * chg_ma - dischg_ma，
 *  s_soc += (net_ma * dt_s / 3600.0f) / BAT_CAPACITY_MAH * 100.0f。
 *
 * 三步保护：
 *   1) 时间基准：s_last_us==0（首次调用）时只建立基准、不积分；
 *   2) dt 保护：dt 非法或超过 SOC_MAX_DT_S 时丢弃该段（任务被挂起后不补积分）；
 *   3) 采样保护：NaN/负电流一律按 0 处理，避免污染积分。
 *
 * 校正链路（静置 OCV 校准）：当充放电流都小于 SOC_OCV_IDLE_MA 时认为端电压≈OCV，
 * 用电压查表值对积分值做小幅融合（SOC_OCV_BLEND），有载时跳过。最后钳位 0~100%。
 *
 * @param dischg_ma 电池总放电电流（mA，正=放电，含电机+系统+OTG 三路）
 * @param chg_ma    电池充电电流（mA，正=充入，仅 IP2366 的 IBAT 可测）
 * @param charging  兼容形参：本实现不依赖它，方向由 dischg_ma/chg_ma 两路数值表达
 */
void coulomb_update_ext(float dischg_ma, float chg_ma, bool charging)
{
    /*
     * charging 形参保留是为了兼容旧调用点；本实现的方向判定完全由
     * dischg_ma / chg_ma 两路数值表达，不再依赖布尔量。
     * 三路数据里只有 IP2366 能测充电电流，故充电量必须由调用方传入。
     */
    (void)charging;

    /* 取当前时间戳（微秒）*/
    const int64_t now = esp_timer_get_time();
    if (s_last_us == 0) {
        /* 首次调用：还没有上一个时刻可算 dt，只建立时间基准、不积分 */
        s_last_us = now;
        return;
    }

    /* 距上次积分的真实时间间隔（秒），并立刻更新基准时刻 */
    const float dt_s = (now - s_last_us) / 1000000.0f;
    s_last_us = now;

    /* dt 非法或过长（任务被挂起）时丢弃该段，不做补偿积分 */
    if (!isfinite(dt_s) || dt_s <= 0.0f || dt_s > SOC_MAX_DT_S) {
        return;
    }

    /* !isfinite(dischg_ma)：x 是 NaN 或 无穷大
    * 采样异常保护：NaN / 负值一律按 0 处理，避免污染积分 */
    if (!isfinite(dischg_ma) || dischg_ma < 0.0f) {
        dischg_ma = 0.0f;
    }
    if (!isfinite(chg_ma) || chg_ma < 0.0f) {
        chg_ma = 0.0f;
    }

    /* 主链路：库仑积分（放电为正扣减，充电按效率打折计入）*/
    const float net_ma = BAT_CHG_EFFICIENCY * chg_ma - dischg_ma;  /* 净电流（正=充入）*/
    /* 净电流 × 时间 → 电量(mAh) → 除以容量 Qn → 折算成 SOC 增量 */
    s_soc += (net_ma * dt_s / 3600.0f) / BAT_CAPACITY_MAH * 100.0f;

    /* 校正链路：仅静置时允许用端电压反查，有载只积分不反查 */
    if (dischg_ma < SOC_OCV_IDLE_MA && chg_ma < SOC_OCV_IDLE_MA) {
        const float v = bat_adc_get_voltage();      /* 读当前电池组电压 */
        if (v >= VBAT_OCV_CAL_MIN && v <= VBAT_OCV_CAL_MAX) {
            const float ocv_soc = voltage_to_soc_f(v);   /* 电压查表得目标 SOC */
            s_soc += (ocv_soc - s_soc) * SOC_OCV_BLEND;  /* 向 OCV 值小幅融合，避免跳变 */
        }
    }

    /* 积分结果钳位到 [0, 100] */
    if (s_soc > 100.0f) {
        s_soc = 100.0f;
    }
    if (s_soc < 0.0f) {
        s_soc = 0.0f;
    }
}

/**
 * @brief 库仑积分兼容接口（单路电流输入）
 *
 * 供旧调用点使用：只有一路电流时，按 charging 方向把它解释成充电或放电电流，
 * 再转调 coulomb_update_ext()。
 *
 * @param current_ma 电流（mA）
 * @param charging   true=把 current_ma 当充电电流；false=当放电电流
 * @note 旧实现充电态传的是 INA199 的放电读数（恒为 0），净积分仍为 0，行为不变。
 */
void coulomb_update(float current_ma, bool charging)
{
    /*
     * 兼容旧接口：调用方只提供一路电流。
     * 放电态把 current_ma 当放电电流；充电态当作充电电流（旧实现传的是
     * INA199 的放电读数，充电时恒为 0，因此净积分仍为 0，行为不变）。
     */
    if (charging) {
        coulomb_update_ext(0.0f, current_ma, true);   /* 单路电流当充电电流 */
    } else {
        coulomb_update_ext(current_ma, 0.0f, false);  /* 单路电流当放电电流 */
    }
}

/*==============================================================================
 * 读写
 *============================================================================*/

/**
 * @brief 读取当前 SOC（只读缓存值，不做计算）
 *
 * s_soc 的更新入口有两个（都在本文件）：
 *   1. coulomb_update_ext() —— 库仑积分主链路 + 静置 OCV 校准，每秒累加；
 *   2. bat_soc_set()        —— 主动设定（如开机用静置电压设初值）。
 * 本函数只返回缓存值，不触发任何计算。
 *
 * 典型调用链（SOC 怎么更新）：
 *   bat_mgr_task()             [service_bat_mgr.c]
 *     → state_machine_step()   [service_bat_mgr.c]  采样 + 合成三路电流
 *     → coulomb_update_ext()   [本文件]            ★ 这里累加 s_soc
 *     → bat_soc_get()          [本文件]            读缓存值对外用（report_ble 等）
 *
 * @return 当前 SOC（%），范围 0~100，带小数
 */
float bat_soc_get(void)
{
    return s_soc;  /* 直接返回缓存值，本文件唯一的 SOC 状态 */
}

/**
 * @brief 主动设置 SOC（%），并重建积分时间基准
 *
 * 入参合法性处理：NaN/Inf 直接忽略；>100 钳到 100；<0 钳到 0。
 * 设置成功后把 s_last_us 清零，使下一次 coulomb_update_ext() 重新建立时间基准，
 * 避免把「设置前的旧时间间隔」算进下一次积分。
 *
 * @param s 目标 SOC（%）
 */
void bat_soc_set(float s)
{
    if (!isfinite(s)) {
        return;  /* 非法值（NaN/Inf）忽略，不改动当前 SOC */
    }
    if (s > 100.0f) s = 100.0f;  /* 钳上限 */
    if (s < 0.0f)   s = 0.0f;    /* 钳下限 */

    s_soc = s;                   /* 更新 SOC */
    /* 主动设定后重建时间基准，避免把设置前的间隔算进下一次积分 */
    s_last_us = 0;
}
