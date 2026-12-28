#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * IP2366 电量计 / 充电管理芯片 —— 数据接口
 * ============================================================================
 *
 * 参考手册：
 *   - IP2366_I2C.pdf（V1.14，寄存器与 I2C 时序）
 *   - 专业电源管理(PMIC)_IP2366规格书.PDF（电气参数、状态机）
 *   - ESP32-S3-WROOM-1U 规格书（I2C 主机能力：Repeated START、时钟拉伸）
 *
 * 【I2C 基本参数】
 *   - 从机地址：手册写「写 0xEA / 读 0xEB」，即 8 位地址；换算成 7 位 = 0x75
 *     （bsp_bat_hw.h 中 IP2366_I2C_ADDR 就是按 7 位定义的）；
 *   - 寄存器地址：**8 位（1 字节）**，不是常见的 16 位；
 *   - 总线速率：100kHz（手册允许 100k~200k）；
 *   - 读时序：写寄存器地址 → Repeated START → 读 1 字节（见 hal_i2c_write_read）。
 *
 * 【时序硬约束（违反会读到错数据或器件不应答）】
 *   1) INT 引脚持续为高 100ms 之后，MCU 才能发起 I2C 访问；
 *   2) MCU 检测到 INT 变低后，必须在 16ms 内停止访问 I2C；
 *   3) 字节组之间、以及 Repeated START 之前，最小间隔 50us；
 *   4) 16 位物理量（电压/电流）必须**先读低 8 位**锁存，再读高 8 位，
 *      否则高低字节可能来自不同采样时刻（见 ip2366_read_u16_low_first）。
 *
 * 【寄存器地址表】
 *   0x02  SYS_CTL2(Vset)  [7:0] 单节充满电压：Vset = N*10mV + 2500mV（最高 4.4V）
 *   0x31  STATE_CTL0   [2:0] 充电状态  [3] 放电输出使能  [4] 充满  [5] 充电中
 *   0x33  STATE_CTL2   [7] Vbus 有电   [6] Vbus 过压     [2:0] 输入电压档位
 *   0x34  TYPEC_STATE  [7] Sink 连接   [6] Src 连接      [5] Src PD  [4] Sink PD
 *   0x38  STATE_CTL3   [5] Vsys 过流   [4] Vsys 短路    （其余位为其他故障）
 *   0x50/0x51  BATV_L/H    电池电压，单位 mV（低字节在前）
 *   0x52/0x53  VSYSV_L/H   系统电压，单位 mV
 *   0x6E/0x6F  IBAT_L/H    电池电流，单位 mA，**有符号**（充电/放电方向靠符号区分）
 *   0x70/0x71  ISYS_L/H    系统电流，单位 mA，有符号
 *   0x77  NTC_CTRL     [7] NTC 激励电流选择：0=20uA，1=80uA
 *   0x78/0x79  VGPIO0_L/H  NTC 引脚电压，单位 mV
 *
 * 【0x33[2:0] 输入电压档位表】
 *   0=无输入  1=5V  2=7V  3=9V  4=12V  5=15V  6=20V  7=28V
 *
 * 【0x31[2:0] 充电状态编码】
 *   0=待机 1=涓流 2=恒流 3=恒压 4=等待 5=充满 6=超时
 * ========================================================================== */

/*
 * IP2366 状态结构。
 *
 * 字段分为两类：
 *   - 原始字段（vbat_mv / ibat_ma / chg_state / fault …）：与寄存器一一对应，
 *     便于对照手册排查问题，也供旧代码使用；
 *   - 语义字段（charging / full / discharging / vbus_ok …）：由原始字段组合得到，
 *     业务层（02_service/bat）应优先使用这些，避免各自重复解释位定义。
 *
 * 内存布局：字段按上述语义分组排列，不按大小重排。实测成员最大对齐为 2，有效数据
 * 35 字节，sizeof = 36（1 字节内部填充 + 1 字节尾部填充）；即使按「大到小」重排仍是
 * 36 字节，省不下空间，只会打散分组、削弱与寄存器文档的对应关系，请勿以「内存对齐」
 * 为由调整字段顺序。若确实要压缩，唯一有效手段是把 18 个 bool 与 chg_state /
 * chg_vbus_code / fault 一起合进 uint32_t 位域（约 20 字节），代价是访问方式全部改成位操作。
 */
typedef struct {
    bool     valid;
    bool     present;

    uint16_t vbat_mv;        /* 电池端电压，mV */
    int16_t  ibat_ma;        /* 电池端电流，mA，按有符号处理 */
    uint16_t vsys_mv;        /* 系统端电压，mV */
    int16_t  isys_ma;        /* 系统端电流，mA */
    uint16_t vbus_mv;        /* 由 Chg_Vbus 档位换算的输入电压，mV */

    uint8_t  chg_state;      /* 0=待机 1=涓流 2=恒流 3=恒压 4=等待 5=充满 6=超时 */
    uint8_t  chg_vbus_code;  /* 0x33[2:0] 输入电压档位原始码 */
    bool     chg_en;         /* 0x31[5] 充电标志 */
    bool     chg_end;        /* 0x31[4] 充满标志 */
    bool     output_en;      /* 0x31[3] 放电输出已打开 */
    bool     charging;       /* 语义：正在充电（含涓流/恒流/恒压/等待） */
    bool     full;           /* 语义：已充满 */
    bool     discharging;    /* 语义：放电输出已打开且不在充电 */

    bool     vbus_ok;        /* 0x33[7] Vbus 有电 */
    bool     vbus_ov;        /* 0x33[6] Vbus 过压 */

    bool     sink_ok;        /* 0x34[7] Type-C Sink 连接 */
    bool     src_ok;         /* 0x34[6] Type-C Src 连接 */
    bool     sink_pd_ok;     /* 0x34[4] Sink PD 连接 */
    bool     src_pd_ok;      /* 0x34[5] Src PD 连接 */

    bool     fault_vsys_oc;  /* 0x38[5] Vsys 输出过流 */
    bool     fault_vsys_scd; /* 0x38[4] Vsys 输出短路 */
    uint8_t  fault;          /* 0x38 原始值 */

    uint16_t ntc_mv;         /* 0x78/0x79 NTC 引脚电压，mV */
    int16_t  temp_c;         /* 由 NTC 换算的温度，℃；temp_valid=false 时无效 */
    bool     temp_valid;
} ip2366_status_t;

/* ---------------------------------------------------------------- 对外接口 */

/**
 * @brief 初始化 I2C 总线、配置 INT 引脚并探测 IP2366（幂等，可重复调用）
 *
 * 执行顺序（顺序本身是手册要求的，不要调换）：
 *   1) hal_i2c_init()               —— 建总线（幂等：总线已存在则直接返回，不重复配置）；
 *   2) ip2366_int_init()            —— 配置 INT 为输入（判断通信窗口的前提）；
 *   3) ip2366_wait_int_ready(120ms) —— 等 INT 持续为高，满足「100ms 后才可访问」；
 *   4) hal_i2c_probe(0x75)          —— 探测器件是否存在；
 *   5) ip2366_read_status()         —— 读一帧状态并打印，便于开机确认；
 *   6) ip2366_configure_charge_voltage() —— 把 Vset(0x02) 覆盖成电池标签 4.15V/节，
 *                                            失败仅告警，不阻塞（仍按 VSET 电阻默认档）。
 *
 * 容错策略：INT 配置失败或等待超时都只告警、继续 probe，
 *          以便兼容「INT 未接到 MCU」的样机（此时跳过窗口检查，直接访问）。
 *
 * @return ESP_OK 在线且首帧读取成功（读失败也只告警）；
 *         ESP_ERR_NOT_FOUND 地址 0x75 无应答（未焊/未上电/地址错）；
 *         其他为总线错误
 */
esp_err_t ip2366_init(void);

/**
 * @brief IP2366 是否在线（本驱动最近一次探测结果）
 *
 * @return true 表示已在 0x75 上探测成功过；false 表示不在线或尚未 init
 */
bool ip2366_is_present(void);

/**
 * @brief 读一次完整状态快照（电压/电流/充电状态/Type-C/故障/NTC）
 *
 * 一次调用共发起 14 次单字节读（5 个状态字节 + 4 组 16 位量 + NTC 组），
 * 全部走 ip2366_read_reg8()，因此每字节都单独做 INT 窗口检查。
 * 读取顺序：先读状态字节（0x31/0x33/0x34/0x38/0x77），再读 16 位物理量，
 * 16 位量内部严格「先低后高」。
 *
 * @param st 输出状态结构，不能为 NULL；进入时会被 memset 清零
 *
 * @return ESP_OK 成功（st->valid = true）；
 *         ESP_ERR_INVALID_ARG st 为空；
 *         ESP_ERR_NOT_FOUND 器件不在线；
 *         ESP_ERR_INVALID_STATE 本次采样撞上 INT 低电平窗口（跳过采样，属正常情况）；
 *         其他为总线/无应答错误（st->valid = false）
 */
esp_err_t ip2366_read_status(ip2366_status_t *st);

/**
 * @brief 读单个 8 位寄存器（调试/诊断用，也供 read_status 内部复用）
 *
 * 事务形态：写 1 字节寄存器地址 → Repeated START → 读 1 字节，随后补 100us 间隔。
 *
 * @param reg   寄存器地址（8 位，如 0x31）
 * @param value 读回值，不能为 NULL
 *
 * @return ESP_OK 成功；
 *         ESP_ERR_INVALID_STATE INT 为低（手册要求 16ms 内停止访问，此处直接放弃本次）；
 *         ESP_ERR_INVALID_ARG 参数非法；其他为总线错误
 *
 * @note 返回值 ESP_ERR_INVALID_STATE 是「预期内的跳过」，上层不应据此判定器件故障。
 */
esp_err_t ip2366_read_reg8(uint8_t reg, uint8_t *value);

/**
 * @brief 写单个 8 位寄存器（配置寄存器用，如 0x02 Vset）
 *
 * 事务形态：写 1 字节寄存器地址 + 1 字节值 → STOP，随后补 100us 间隔。
 * 与 read_reg8 一样，事务前做 INT 窗口检查（INT 变低后 16ms 内停止访问）。
 *
 * @param reg   寄存器地址（8 位）
 * @param value 待写入值
 *
 * @return ESP_OK 成功；ESP_ERR_INVALID_STATE INT 为低（本次放弃）；
 *         ESP_ERR_INVALID_ARG 参数非法；其他为总线错误
 */
esp_err_t ip2366_write_reg8(uint8_t reg, uint8_t value);

/**
 * @brief 把单节充满电压（0x02 Vset）配置成电池标签值（BAT_CELL_FULL_MV），并读回校验
 *
 * 背景：IP2366 上电默认充满电压由 VSET 引脚外接电阻决定（规格书 §11.6 档位只有
 * 4.1V/4.2V/4.35V/4.4V，无 4.15V），故上电后用 I2C 覆盖 0x02[7:0]。
 *
 * 流程：读当前值 → 已等于目标则跳过 → 写目标值 → 读回校验一致才算成功。
 * 失败不致命（仍按电阻默认档充电），仅告警。
 *
 * @return ESP_OK 成功（或已等于目标）；ESP_ERR_NOT_FOUND 器件不在线；
 *         ESP_ERR_INVALID_STATE 撞 INT 窗口；其他为总线/校验失败
 */
esp_err_t ip2366_configure_charge_voltage(void);

/**
 * @brief 配置 IP2366 的 INT 引脚为普通输入（不用中断，纯电平判断）
 *
 * 引脚号定义在 00_common/board_pins.h：BOARD_IP2366_INT_GPIO，有效电平为 IP2366_INT_ACTIVE_LEVEL。
 * 成功后会置位内部标志 s_int_inited，之后 read_reg8 才开始做窗口检查。
 *
 * @return ESP_OK 成功；其他为 gpio_config 失败原因
 */
esp_err_t ip2366_int_init(void);

/**
 * @brief 查询当前是否处于「允许 I2C 通信」窗口
 *
 * 判定方式：读取 INT 电平并与 IP2366_INT_ACTIVE_LEVEL（手册为高有效）比较。
 *
 * @return true 允许访问；false 器件忙/休眠中，此刻不应发起 I2C 事务
 */
bool ip2366_int_ready(void);

#ifdef __cplusplus
}
#endif
