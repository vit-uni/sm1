#include "bsp_fuel_gauge.h"

#include <string.h>

#include "bsp_bat_ip2366.h"

/* ============================================================================
 * 电量计适配层（fuel gauge abstraction）
 * ============================================================================
 *
 * 【存在意义】
 * 上层（02_service/bat）只认 bsp_fuel_gauge_status_t，不认具体芯片。
 * 换芯片（IP2366 → 其他 PMIC）时，只需在本文件把调用换成新芯片驱动，
 * 并在 bsp_fuel_gauge_init/read_status 里做字段映射，业务层零改动。
 *
 * 【与 I2C 的关系】
 * 本文件**不直接碰 I2C**：所有寄存器地址、时序窗口、低字节优先等协议细节
 * 都在 bsp_bat_ip2366.c（IP2366 专用驱动）里，总线时序在 05_hal/hal_i2c.c 里。
 * 这样分层好处是：换芯片不用动总线封装，换总线（I2C→SPI）不用动芯片驱动。
 *
 * 【错误处理约定】
 * 读失败时返回非 ESP_OK，并把输出结构体清零（保留 present 真实值），
 * 上层据此走「ADC 降级」路径，不会误用上一次的残值。
 * ========================================================================== */

/**
 * @brief 初始化电量计设备
 *
 * 转发到具体芯片驱动 ip2366_init()（内部会初始化 I2C 总线并探测 IP2366 芯片）。
 * 上层 bat_mgr_init() 通过本接口初始化电量计，不感知具体芯片型号。
 *
 * @return ESP_OK 初始化成功；否则返回芯片驱动的具体错误码
 */
esp_err_t bsp_fuel_gauge_init(void)
{
    /* 直接转发到 IP2366 专用驱动，本适配层不直接操作硬件 */
    return ip2366_init();
}

/**
 * @brief 查询电量计芯片是否在线（只读缓存，不重新探测）
 *
 * 转发到 ip2366_is_present()，它返回的是「开机 ip2366_init() 里 hal_i2c_probe()
 * 的探测结果缓存 s_present」。
 *
 * 判断原理：I2C 探测 = 向从机地址 0x75 发「START + 地址字节」，看第 9 个时钟
 * 是否有 ACK 应答——有 ACK=在线，无 ACK(NACK)=不在线（未焊/未上电/地址错）。
 *
 * 注意：这是「开机时」的在线状态，不是实时探测。运行中芯片被拔掉时本函数仍
 * 可能返回 true，需配合 bsp_fuel_gauge_read_status() 的真实 I2C 读结果一起判断：
 *     fg_ok = is_present() && read_status()==ESP_OK
 *
 * @return true 开机探测时芯片在线；false 不在线
 */
bool bsp_fuel_gauge_is_present(void)
{
    /* 直接转发到 IP2366 专用驱动（读缓存，不重新探测） */
    return ip2366_is_present();
}

/**
 * @brief 读取一次完整电池状态，并把 IP2366 专用结构映射成通用结构
 *
 * 流程：
 *   1. 空指针保护：st 为 NULL 时返回 ESP_ERR_INVALID_ARG；
 *   2. 调 ip2366_read_status() 把芯片原始状态读到 ip2366_status_t ipst；
 *   3. 读失败：把输出结构体清零（present 保留真实值），返回错误码，
 *      上层据此走「ADC 降级」路径，不会误用上一次的残值；
 *   4. 读成功：逐字段把 ipst 映射到通用的 bsp_fuel_gauge_status_t，返回 ESP_OK。
 *
 * 判断原理：返回 ESP_OK 只表示「此刻通过 I2C 成功读到了 14 个寄存器字节」
 * （芯片还有 ACK 应答、字节读回来了），它【不校验】读到的值是否在合理范围——
 * 值是否合理由上层 service_bat_mgr 判断。所以只有
 *     fg_ok = is_present() && 本函数==ESP_OK
 * 同时成立，才代表「芯片在线且此刻能正常通信」，fg 数据才可信。
 *
 * @param st 输出参数，接收完整电池状态（电压/电流/充电/故障/温度等）
 * @return ESP_OK 成功；ESP_ERR_INVALID_ARG 参数为空；其他为 I2C 读取错误
 */
esp_err_t bsp_fuel_gauge_read_status(bsp_fuel_gauge_status_t *st)
{
    /* 空指针保护：上层误传 NULL 时不崩溃 */
    if (st == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 先读到芯片专用结构 ipst，再映射成通用结构 */
    ip2366_status_t ipst;
    esp_err_t ret = ip2366_read_status(&ipst);
    if (ret != ESP_OK) {
        /* 读失败：清零输出（避免残留旧值），但 present 保留真实在线状态 */
        memset(st, 0, sizeof(*st));
        st->present = ip2366_is_present();
        return ret;
    }

    /* 读成功：先整体清零，再逐字段映射，保证未赋字段是确定的 0 */
    memset(st, 0, sizeof(*st));

    /* —— 基本状态 —— */
    st->valid   = ipst.valid;      /* 数据有效标志 */
    st->present = ipst.present;    /* 芯片是否在线 */

    /* —— 电压 / 电流 —— */
    st->vbat_mv = ipst.vbat_mv;    /* 电池端电压，mV */
    st->ibat_ma = ipst.ibat_ma;    /* 电池端电流，mA（正负方向由芯片定义） */
    st->vsys_mv = ipst.vsys_mv;    /* 系统端电压，mV */
    st->isys_ma = ipst.isys_ma;    /* 系统端电流，mA */
    st->vbus_mv = ipst.vbus_mv;    /* 输入电压，mV */

    /* —— 充电状态 —— */
    st->chg_state   = ipst.chg_state;    /* 原始充电状态（0~6 档） */
    st->charging    = ipst.charging;     /* 是否正在充电 */
    st->full        = ipst.full;         /* 是否已充满 */
    st->discharging = ipst.discharging;  /* 是否在放电 */
    st->vbus_ok     = ipst.vbus_ok;      /* 输入 Vbus 是否有电 */
    st->vbus_ov     = ipst.vbus_ov;      /* 输入 Vbus 是否过压 */

    /* —— 故障标志 —— */
    st->fault_vsys_oc  = ipst.fault_vsys_oc;   /* Vsys 输出过流 */
    st->fault_vsys_scd = ipst.fault_vsys_scd;  /* Vsys 输出短路 */
    st->fault          = ipst.fault;           /* 故障寄存器原始值 */

    /* —— 温度 —— */
    st->ntc_mv     = ipst.ntc_mv;     /* NTC 引脚电压，mV */
    st->temp_c     = ipst.temp_c;     /* 温度，℃ */
    st->temp_valid = ipst.temp_valid; /* 温度是否有效 */

    return ESP_OK;
}

/**
 * @brief 读芯片单个寄存器（调试/诊断用）
 *
 * 转发到 ip2366_read_reg8()，供串口调试直接读 IP2366 的某个寄存器。
 *
 * @param reg   寄存器地址
 * @param value 输出参数，接收读到的 1 字节寄存器值
 * @return ESP_OK 成功；其他为 I2C 读取错误
 */
esp_err_t bsp_fuel_gauge_read_register(uint8_t reg, uint8_t *value)
{
    /* 直接转发到 IP2366 专用驱动 */
    return ip2366_read_reg8(reg, value);
}
