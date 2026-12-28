#include "service_bat_mgr.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "bsp_bat_adc.h"
#include "bsp_bat_hw.h"
#include "bsp_fuel_gauge.h"
#include "bsp_sensor.h"
#include "middleware_gatt_svc.h"

static const char *TAG = "BAT_MGR";

static bat_state_t s_state = BAT_ST_IDLE;           /* 电池充放电保护状态机当前状态 */
static float s_voltage = 0.0f;                      /* 电池组电压（V），每周期更新 */
static float s_dischg_current_ma = 0.0f;            /* 电池总放电电流（电机 + 系统 + OTG），正=放电 */
static float s_chg_current_ma = 0.0f;               /* 电池总充电电流（IP2366 IBAT，流入电池），正=充电 */
static float s_motor_current_ma = 0.0f;   /* 电机支路电流（INA199/GPIO1） */
static float s_sys_current_ma = BAT_SYS_IDLE_MA;    /* 系统负载电流 I_SYS（暂定常量代入，待实测回填） */
static float s_otg_current_ma = 0.0f;               /* C 口 OTG 对外放电电流（非充电时的 |IBAT|），本产品无 OTG，通常 0 */
static float s_temp_c = 25.0f;                      /* 电池温度（℃） */
static uint32_t s_fault_flags = 0;                  /* 故障锁存标志位（bit0=OV bit1=UV bit2=TEMP bit3=OC） */
static bool s_charging = false;                     /* 当前是否在充电 */

static bool s_low_flag = false;                     /* 低电量标志（带滞回） */
static bool s_critical_flag = false;                /* 临界低电标志（带滞回） */

/**
 * @brief 电压趋势判断充电（IP2366 读不到时的降级方案）
 *
 * 当 IP2366 不在线或读取失败时，拿不到充电标志，改用电池电压趋势判断：
 *   - 电压持续上升（每周期升 >0.05V，连续 >3 次）→ 判定充电中；
 *   - 电压基本不变（|ΔV|<0.02V）→ 累计稳定次数，并清零上升计数；
 *   - 电压下降 → 清零上升计数。
 * 此外，若电压已接近满电（>VBAT_FULL-0.3V）且持续稳定（>30 次），判定已充满、不再充电。
 *
 * @return true 判定为充电中；false 未充电
 */
static bool detect_charging_by_voltage(void)
{
    static float last_v = 0;        /* 上一周期的电压 */
    static int rising_cnt = 0;      /* 连续上升计数 */
    static int stable_cnt = 0;      /* 连续稳定计数 */
    bool charging = false;          /* 本次判定结果 */

    /* 电压明显上升：累计上升次数，清零稳定计数 */
    if (s_voltage > last_v + 0.05f) {
        rising_cnt++;
        stable_cnt = 0;
        if (rising_cnt > 3) charging = true;   /* 连续上升 >3 次才认充电，抗抖动 */
    } else if (fabsf(s_voltage - last_v) < 0.02f) {
        /* 电压基本不变：累计稳定次数，清零上升计数 */
        stable_cnt++;
        rising_cnt = 0;
    } else {
        /* 电压下降：清零上升计数 */
        rising_cnt = 0;
    }
    last_v = s_voltage;   /* 记住本次电压，供下一周期比较 */

    /* 已接近满电且长期稳定：判定充满，不再充电 */
    if (s_voltage > VBAT_FULL - 0.3f && stable_cnt > 30) {
        charging = false;
    }
    return charging;
}

/**
 * @brief 在满足条件时执行 INA199 零点标定
 *
 * 三个条件必须同时成立，缺一不可：
 *   1) 未充电 —— 充电时 INA199 输出被负向钳位在 0V，标出来的是钳位值而非真实失调；
 *   2) 电机停转 —— R11 串在电机支路上，电机一转就有真实电流混进「零点」；
 *   3) 电机支路电流读数接近 0 —— 兜底校验，防止 V_MOTOR 上还挂着其他负载。
 *
 * 第 1 条是本次「运行中补标定」的关键：开机时若插着充电器，bat_mgr_init()
 * 会跳过标定，等拔掉适配器、电机停转后由本函数补上，无需把零点写进 flash。
 *
 * @param fg_ok 本次 fg 是否读取成功
 * @param fg    电量计状态（fg_ok 为假时不会被访问）
 * @param scene 日志里标注的触发场景
 * @return true 已标定（本次成功或此前已完成）；false 条件不满足或标定失败
 */
static bool calibrate_zero_if_idle(bool fg_ok, const bsp_fuel_gauge_status_t *fg,
                                   const char *scene)
{
    if (bat_adc_zero_calibrated()) {
        return true;    /* 已标定，不再重复采样 */
    }
    if (!fg_ok) {
        return false;   /* 拿不到充电状态，不冒险标定 */
    }
    if (fg->vbus_ok || fg->charging) {
        return false;   /* Vbus 有电或正在充电：INA199 输出被钳位/有电流，标定会失真 */
    }
    if (sensor_get_rpm() > BAT_ZERO_CAL_MAX_RPM) {
        return false;   /* 电机在转：R11 上有真实电流，不能当零点 */
    }
    if (bat_adc_get_current_a() > BAT_ZERO_CAL_MAX_A) {
        return false;   /* 电机支路仍有电流：兜底拒绝，防止 V_MOTOR 上还挂着负载 */
    }

    if (bat_adc_calibrate_zero() != ESP_OK) {
        return false;   /* 标定失败（采样失败或结果超出合理范围） */
    }

    ESP_LOGI(TAG, "INA199 零点标定完成（%s）", scene);
    return true;
}

/**
 * @brief 控制输出开关（TODO: 填实际 GPIO）
 *
 * 根据状态机结论决定是否给外部负载供电：正常态开、保护态关。
 * 目前 enable 参数暂未使用，等硬件确定后填实际 GPIO 控制。
 *
 * @param enable true=打开输出；false=关闭输出
 */
static void set_output(bool enable)
{
    (void)enable;   /* TODO: 填实际 GPIO 控制逻辑 */
}

/**
 * @brief 根据当前状态执行对应的输出动作
 *
 * 把状态机结果映射成输出开关：
 *   - 正常态（IDLE/CHARGING/FULL/LOW_BATT）：打开输出；
 *   - 临界低电 CRITICAL：不动作（保持现状，等进入保护或恢复）；
 *   - 保护/故障态（PROTECT_OV/UV/OC/TEMP/FAULT_LATCH）：关闭输出。
 *
 * @param st 当前状态
 */
static void state_action(bat_state_t st)
{
    switch (st) {
    case BAT_ST_IDLE:
    case BAT_ST_CHARGING:
    case BAT_ST_FULL:
        set_output(true);   /* 正常态：打开输出 */
        break;
    case BAT_ST_LOW_BATT:
        set_output(true);   /* 低电仍维持输出，直到进入保护 */
        break;
    case BAT_ST_CRITICAL:
        break;              /* 临界低电：暂不动输出 */
    case BAT_ST_PROTECT_OV:
    case BAT_ST_PROTECT_UV:
    case BAT_ST_PROTECT_OC:
    case BAT_ST_PROTECT_TEMP:
    case BAT_ST_FAULT_LATCH:
        set_output(false);  /* 保护/故障态：关闭输出 */
        break;
    default:
        break;
    }
}

/**
 * @brief 电池充放电保护状态机：采样 → 电流合成 → 保护判定 → 状态转移 → 状态动作
 *
 * 这是电池管理的核心状态机，每个采样周期（1s）推进一次。具体指
 * 「电池充放电保护状态机」，状态集合见 bat_state_t：
 *   IDLE / CHARGING / FULL / LOW_BATT / CRITICAL /
 *   PROTECT_OV / PROTECT_UV / PROTECT_TEMP / PROTECT_OC / FAULT_LATCH
 *
 * 按顺序做 5 件事（函数体内有同序号标注，一一对应）：
 *   1) 采样：读电机支路电流（INA199）、IP2366 电量计（IBAT/充电标志/温度）、当前 SOC；
 *   2) 电流合成：把电机 + IBAT + 系统负载三路合成
 *      s_chg_current_ma（充电）/ s_dischg_current_ma（放电）/ s_otg_current_ma（OTG）；
 *   3) 保护判定：算 sw_ov/sw_uv/sw_oc/sw_temp_chg/sw_temp_dis 五个保护条件；
 *   4) 状态转移：按当前状态 + 条件，推进 s_state 状态机；
 *   5) 状态动作：state_action() 根据新状态控制输出开关。
 *
 * 注意：本函数【不做】SOC 库仑积分——积分在 coulomb_update_ext()（service_bat_soc.c），
 * 由 bat_mgr_task() 在本函数之后调用。本函数只 bat_soc_get() 读缓存 SOC 判 low/critical
 * 标志，并顺带把三路电流合成好作为积分的输入（顺序要求见 bat_mgr_task）。
 */
static void state_machine_step(void)
{
    /* 1) 采样：读当前 SOC、电机电流、IP2366 电量计（IBAT/充电标志/温度）*/
    float soc = bat_soc_get();

    /*
     * 电机支路电流（INA199 / GPIO1）：R11(10mΩ) 串在 VBAT_N 与 V_MOTOR 之间，
     * 是电池总放电电流的三路之一（另一路是 IBAT，第三路是 I_SYS 模型）。
     * 只积分 IBAT 会导致电机工作时电量不掉。
     */
    s_motor_current_ma = bat_adc_get_current_ma();

    bsp_fuel_gauge_status_t fg;
    /* 电量计IP2366是否在线(IIC协议正常) && IIC能否成功读到寄存器值/状态：两者都真，fg 数据才可信（&& 短路：在线才去读） */
    const bool fg_ok = bsp_fuel_gauge_is_present() &&
                       (bsp_fuel_gauge_read_status(&fg) == ESP_OK);
    if (fg_ok) {
        s_charging = fg.charging;

        /*
         * 2) 电流合成：净电流公式（正 = 充入电池）：
         *   I_bat = s × |IBAT| × η − I_motor − I_SYS
         *
         * IBAT（0x6E/0x6F）只覆盖流经 R14(5mΩ) 的 IP2366 支路：充电 + C 口 OTG 放电。
         * 寄存器无符号位，方向靠充电标志判定：
         *   - 充电中：IBAT 是流入电池的充电电流 → 计入 s_chg（积分时乘 η）；
         *   - 非充电：IBAT 即 C 口 OTG 对外放电电流 I_otg → 计入 s_dischg（本产品无 OTG，通常≈0）。
         * 电机电流与系统负载始终计入 s_dischg。
         */
        const float ibat_abs = fabsf((float)fg.ibat_ma);
        if (fg.charging) {
            s_chg_current_ma    = ibat_abs;
            s_dischg_current_ma = s_motor_current_ma + s_sys_current_ma;
            s_otg_current_ma      = 0.0f;
        } else {
            s_chg_current_ma    = 0.0f;
            s_otg_current_ma      = ibat_abs;
            s_dischg_current_ma = s_otg_current_ma + s_motor_current_ma + s_sys_current_ma;
        }

        if (fg.temp_valid) {
            s_temp_c = fg.temp_c;
        }
    } else {
        /*
         * IP2366 不在线或读取失败：IBAT 取 0，放电只靠电机 + 系统两路。
         * 充电方向改用电压趋势判断，精度下降但不会漏掉放电电量。
         */
        s_charging = detect_charging_by_voltage();
        s_chg_current_ma    = 0.0f;
        s_otg_current_ma      = 0.0f;
        s_dischg_current_ma = s_motor_current_ma + s_sys_current_ma;
    }

    /*
     * 运行中补标定：开机时若插着充电器，bat_mgr_init() 的标定会被跳过，
     * 这里在首次满足「未充电 + 电机停转 + 电流接近 0」时补上。
     * 已标定过则本调用直接返回，不重复采样。
     */
    (void)calibrate_zero_if_idle(fg_ok, &fg, "运行中静置");

    /* 用 SOC 判低电/临界标志（带滞回：低于下限置位，高于上限清除）*/
    if (soc < SOC_LOW)              s_low_flag = true;
    if (soc > SOC_LOW_RECOVER)      s_low_flag = false;
    if (soc < SOC_CRITICAL)         s_critical_flag = true;
    if (soc > SOC_CRITICAL_RECOVER) s_critical_flag = false;

    /* 3) 保护判定：5 个 sw_* 都是「比较表达式」的返回值——成立=1(true)，不成立=0(false) */
    bool sw_ov = (s_voltage > VBAT_OV_LIMIT);      /* 过压：电压 > VBAT_OV_LIMIT(25.5V) */
    bool sw_uv = (s_voltage < VBAT_UV_LIMIT);      /* 欠压：电压 < VBAT_UV_LIMIT(18.0V) */
    bool sw_oc = (s_dischg_current_ma > OVER_CURRENT_MA);  /* 过流：放电电流 > OVER_CURRENT_MA(5000mA) */
    bool sw_temp_chg = (s_temp_c < TEMP_CHG_MIN || s_temp_c > TEMP_CHG_MAX);  /* 充电温度越界：<0℃ 或 >45℃ */
    bool sw_temp_dis = (s_temp_c < TEMP_DISCHG_MIN ||
                        s_temp_c > TEMP_DISCHG_MAX);  /* 放电温度越界：<-20℃ 或 >60℃ */

    /* 4) 状态转移：按当前状态 + 保护条件推进 s_state 状态机 */
    switch (s_state) {
    case BAT_ST_IDLE:   /* 空闲态：无充电、无低电、无保护 */
        if (sw_ov)                  s_state = BAT_ST_PROTECT_OV;
        else if (sw_uv)             s_state = BAT_ST_PROTECT_UV;
        else if (sw_oc)             s_state = BAT_ST_PROTECT_OC;
        else if (sw_temp_dis)       s_state = BAT_ST_PROTECT_TEMP;
        else if (s_charging)        s_state = BAT_ST_CHARGING;
        else if (s_critical_flag)   s_state = BAT_ST_CRITICAL;
        else if (s_low_flag)        s_state = BAT_ST_LOW_BATT;
        break;

    case BAT_ST_CHARGING:   /* 充电中：保护优先；停止充电 → 充满或回空闲 */
        if (sw_ov)                  s_state = BAT_ST_PROTECT_OV;
        else if (sw_temp_chg)       s_state = BAT_ST_PROTECT_TEMP;
        else if (sw_oc)             s_state = BAT_ST_PROTECT_OC;
        else if (!s_charging) {
            if (s_voltage > VBAT_FULL - 0.3f) s_state = BAT_ST_FULL;
            else s_state = BAT_ST_IDLE;
        }
        break;

    case BAT_ST_FULL:   /* 充满：降到回充阈值 → 重新充电；停止充电 → 回空闲 */
        if (s_voltage < VBAT_RECHARGE) s_state = BAT_ST_CHARGING;
        else if (!s_charging)          s_state = BAT_ST_IDLE;
        break;

    case BAT_ST_LOW_BATT:   /* 低电量：充电优先，其次欠压/临界，恢复后回空闲 */
        if (s_charging)             s_state = BAT_ST_CHARGING;
        else if (sw_uv)             s_state = BAT_ST_PROTECT_UV;
        else if (s_critical_flag)   s_state = BAT_ST_CRITICAL;
        else if (!s_low_flag)       s_state = BAT_ST_IDLE;
        break;

    case BAT_ST_CRITICAL:   /* 临界低电：充电优先，其次欠压，恢复后回空闲 */
        if (s_charging)             s_state = BAT_ST_CHARGING;
        else if (sw_uv)             s_state = BAT_ST_PROTECT_UV;
        else if (!s_critical_flag)  s_state = BAT_ST_IDLE;
        break;

    /* 4 个保护态：记录对应故障位（bit0~3）后统一转入故障锁存 */
    case BAT_ST_PROTECT_OV:  s_fault_flags |= (1 << 0); s_state = BAT_ST_FAULT_LATCH; break;  /* 过压保护 */
    case BAT_ST_PROTECT_UV:  s_fault_flags |= (1 << 1); s_state = BAT_ST_FAULT_LATCH; break;  /* 欠压保护 */
    case BAT_ST_PROTECT_TEMP:s_fault_flags |= (1 << 2); s_state = BAT_ST_FAULT_LATCH; break;  /* 温度保护 */
    case BAT_ST_PROTECT_OC:  s_fault_flags |= (1 << 3); s_state = BAT_ST_FAULT_LATCH; break;  /* 过流保护 */

    case BAT_ST_FAULT_LATCH:   /* 故障锁存：所有保护条件都解除后才退出、回空闲 */
        if (!sw_ov && !sw_uv && !sw_oc && !sw_temp_chg && !sw_temp_dis) {
            s_fault_flags = 0;
            s_state = BAT_ST_IDLE;
        }
        break;
    default: s_state = BAT_ST_IDLE; break;   /* 兜底：未知状态回空闲 */
    }

    /* 5) 状态动作：按新状态控制输出开关 */
    state_action(s_state);
}

/**
 * @brief 估算剩余可用时间（分钟）
 *
 * 用电池总放电电流和 SOC 估算：剩余时间 = (SOC × 容量) / 放电电流。
 * 必须用电池端总放电电流（s_dischg_current_ma），不能用电机支路电流，
 * 否则会漏掉系统/OTG 负载，剩余时间严重偏乐观。
 *
 * @return 剩余分钟；放电电流 <50mA 或无法估算时返回 0xFFFF（表示"未知/很长"）
 */
static uint16_t estimate_remain_min(void)
{
    /* 电流过小（近似静置）时无法可靠估算，返回 0xFFFF 表示未知 */
    if (s_dischg_current_ma < 50.0f) return 0xFFFF;
    /* 剩余小时 = SOC% × 容量(mAh) / 放电电流(mA) */
    float remain_h = (bat_soc_get() / 100.0f) * BAT_CAPACITY_MAH
                     / s_dischg_current_ma;
    float min = remain_h * 60.0f;   /* 转成分钟 */
    if (min > 65534) min = 65534;   /* 上限保护，避免超出 uint16 表示范围 */
    return (uint16_t)min;
}

/**
 * @brief BLE 上报电池状态（弱符号，由 ble 模块实现）
 *
 * 声明为 weak：若链接时没有 ble 模块提供强实现，就用这里的空实现，
 * 避免电池模块因缺少 ble 依赖而链接失败。实际由 03_middleware 的 ble 模块
 * 覆盖实现，把电池状态打包成 BLE 通知发出去。
 *
 * @param p 电池状态载荷
 */
__attribute__((weak))
void bat_ble_notify(const bat_status_payload_t *p)
{
    (void)p;   /* 弱符号空实现，什么都不做 */
}

/**
 * @brief 周期性 BLE 上报电池状态（状态变化立即报，否则每 5s 报一次）
 *
 * 为避免高频刷 BLE，只在两种情况下上报：
 *   1) 状态机状态发生变化（s_state != last_st）；
 *   2) 距上次上报超过 5 秒。
 * 上报内容为 bat_status_payload_t：SOC/电压/电流/温度/状态/故障/剩余分钟。
 */
static void report_ble(void)
{
    static uint32_t last_ms = 0;                /* 上次上报时间戳（ms） */
    static bat_state_t last_st = BAT_ST_IDLE;   /* 上次上报时的状态 */
    uint32_t now_ms = esp_timer_get_time() / 1000;  /* 当前时间戳（ms） */

    /* 状态变了或超过 5s 才上报 */
    bool need = (s_state != last_st) || (now_ms - last_ms > 5000);
    if (!need) return;

    /* 组装上报载荷（各字段做类型收窄） */
    bat_status_payload_t p = {
        .soc        = (uint8_t)bat_soc_get(),        /* SOC，% */
        .voltage_mv = (uint16_t)(s_voltage * 1000),  /* 电压，mV */
        .current_ma = (int16_t)s_dischg_current_ma,  /* 总放电电流，mA */
        .temp_c     = (int8_t)s_temp_c,              /* 温度，℃ */
        .chg_state  = (uint8_t)s_state,              /* 状态机状态 */
        .fault_flags= (uint8_t)s_fault_flags,        /* 故障标志位 */
        .remain_min = estimate_remain_min(),         /* 剩余分钟 */
    };
    bat_ble_notify(&p);   /* 调（可能被 ble 模块覆盖的）上报函数 */

    last_ms = now_ms;     /* 记录本次上报时间和状态 */
    last_st = s_state;
}

/**
 * @brief BLE 文本调试上报：电池电压 + 电机电流（蓝牙助手直接可见）
 *
 * 每秒发一条 ASCII 文本，例如 "V22.88 I9970 O3.155"：
 *   V = 电池电压(V)，I = 电机电流(mA)，O = INA199 输出 VOUT(V)。
 * 必须控制在 20 字节内：APP 不发起 MTU 协商时 ATT_MTU=23，
 * 单条通知有效载荷只有 MTU-3=20 字节，超长部分会被截断（如 "(VO"）。
 * 串口日志保留完整格式（含 "VOUT = "），蓝牙端用短字段。
 * 未连接时 send_notification 内部直接返回，安全。
 */
static void report_bat_text_ble(void)
{
    char msg[24];
    int n = snprintf(msg, sizeof(msg), "V%.2f I%d O%.3f",
                     s_voltage, (int)(s_motor_current_ma + 0.5f),
                     bat_adc_get_current_vout());
    if (n > (int)sizeof(msg) - 1)
        n = (int)sizeof(msg) - 1;
    if (n > 0)
        send_notification(current_conn_handle, (uint8_t *)msg, (uint16_t)n);
}

/**
 * @brief 电池管理主任务（独立 FreeRTOS 任务，每秒一个采样周期）
 *
 * 每个周期做 4 件事：
 *   1. 读电池电压（bat_adc_get_voltage）；
 *   2. state_machine_step()：采样 + 电流合成 + 保护状态机推进；
 *   3. coulomb_update_ext()：库仑积分更新 SOC（必须在状态机之后，见下）；
 *   4. report_ble()：按需上报 BLE。
 *
 * 顺序要求：先 state_machine_step() 刷新 s_charging 与充放电流，再积分coulomb_update_ext()。
 * 历史实现把 coulomb_update 放前面，用的是上一周期的 s_charging，方向判定滞后 1s。
 *
 * @param arg FreeRTOS 任务参数（未使用）
 */
void bat_mgr_task(void *arg)
{
    ESP_LOGI(TAG, "电池管理任务启动");

    while (1) {
        /*1. 读电池电压 */
        s_voltage = bat_adc_get_voltage();   

        /*2.采样 + 电流合成 + 保护状态机推进
         * 积分输入是电池净电流：s_chg_current_ma（IBAT 充电侧，积分时乘 η）
         * 与 s_dischg_current_ma（电机 + 系统 + OTG 三路放电之和）。
         */
        state_machine_step();           

        /*3. 库仑积分更新 SOC（必须在状态机之后(state_machine_step())）*/
        coulomb_update_ext(s_dischg_current_ma, s_chg_current_ma, s_charging);

        report_ble();

        /* 文本调试上报：每秒把 V_BAT 与 I_motor 发给蓝牙助手 */
        report_bat_text_ble();

        /* 调试日志：周期性打印 ADC 采样链路（电压/电机电流/系统电流/充放电流/SOC） */
        ESP_LOGI(TAG, "采样: V_BAT=%.2fV I_motor=%.1fmA (VOUT = %.3fV) I_sys=%.0fmA I_dis=%.1fmA I_chg=%.1fmA I_otg=%.1fmA soc=%.1f%%",
                 s_voltage, s_motor_current_ma, bat_adc_get_current_vout(), s_sys_current_ma,
                 s_dischg_current_ma, s_chg_current_ma, s_otg_current_ma, bat_soc_get());

        vTaskDelay(pdMS_TO_TICKS(1000));   /* 1s 采样周期 */
    }
}

/**
 * @brief 电池管理模块初始化（开机调用一次）
 *
 * 流程：
 *   1. 初始化 IP2366 电量计（ADC 已由 device_init() 提前初始化，这里不再重复）；
 *   2. 尝试 INA199 零点标定（仅在「未充电 + 电机停转」时成功，否则跳过、运行中补）；
 *   3. 读一次静置电压，用它给 SOC 一个合理初值，避免任务启动前读到默认 100%。
 *
 * @return ESP_OK（电量计初始化失败也不阻塞启动，仅告警）
 */
esp_err_t bat_mgr_init(void)
{
    /* 1. 初始化电量计；ADC 已由 device_init() 初始化，避免重复创建 ADC 单元 */
    esp_err_t ret = bsp_fuel_gauge_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "fuel gauge init failed: %s", esp_err_to_name(ret));
    }

    /*
     * 2. INA199 零点标定：必须在无放电电流、未充电时做。
     *   - 电机未启动：开机阶段天然满足；
     *   - 未充电：充电时 INA199 输出被负向钳位，零点会被拉低，反而引入误差。
     * 因此先读一次 IP2366 确认 Vbus 无电且不在充电，否则跳过（零点按 0 处理）。
     */
    bsp_fuel_gauge_status_t fg = {0};
    /* 电量计在线 且 成功读到状态时 fg_ok 才为 true（&& 短路：在线才去读） */
    const bool fg_ok = bsp_fuel_gauge_is_present() &&
                       (bsp_fuel_gauge_read_status(&fg) == ESP_OK);

    if (!calibrate_zero_if_idle(fg_ok, &fg, "开机")) {
        /*
         * 开机不满足条件（插着适配器 / 正在充电 / IP2366 状态不可用）时先跳过，
         * 零点保持 0（等效于不补偿）。运行中由 state_machine_step() 在首次
         * 静置时补标，因此不需要把零点写进 flash。
         */
        ESP_LOGW(TAG, "跳过 INA199 零点标定（%s），将在运行中首次静置时补标",
                 fg_ok ? "Vbus 有电或正在充电" : "IP2366 状态不可用");
    }

    /* 3. 用静置电压给 SOC 初值，避免任务启动前对外读到默认 100% */
    s_voltage = bat_adc_get_voltage();
    bat_soc_set(voltage_to_soc_f(s_voltage));

    ESP_LOGI(TAG, "初始化完成: v=%.2fV, soc=%.1f%%, fuel_gauge=%s",
             s_voltage, bat_soc_get(),
             bsp_fuel_gauge_is_present() ? "存在" : "不存在");
    return ESP_OK;
}

/* —— 对外状态读取接口 —— */
bat_state_t bat_mgr_get_state(void) { return s_state; } /* 当前状态机状态 */
