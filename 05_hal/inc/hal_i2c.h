#ifndef HAL_I2C_H
#define HAL_I2C_H

#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 通用 I2C 主机总线封装（05_hal 层）
 * ============================================================================
 *
 * 本文件只做「总线 + 设备句柄 + 一次完整事务」的封装，不含任何芯片语义：
 *   - 芯片寄存器地址、位定义、时序窗口等一律由 04_bsp/src/chip 下的驱动负责；
 *   - 这样换一颗 I2C 从设备时，只改 04_bsp，不动这里。
 *
 * 【地址约定】
 * 此处所有 API 的 addr 参数都是 **7 位从机地址**（不含读写位）。
 * 例：IP2366 手册给出「写 0xEA / 读 0xEB」，右移一位即 0x75，所以调用时传 0x75，
 *     不是 0xEA。传 8 位地址会直接读不到设备（probe 返回 ESP_ERR_NOT_FOUND）。
 *
 * 【引脚定义】
 * 引脚为集中定义，硬件确认原理图后只改这两个宏，全工程无第二处：
 *   HAL_I2C_SCL_GPIO / HAL_I2C_SDA_GPIO
 * 注意：05_hal 不允许 include 04_bsp 的 bsp_bat_hw.h，避免 HAL 反向依赖 BSP。
 *
 * 【参数取值依据】
 *   - 速率：IP2366 手册建议 100k~200k，此处取 100kHz（标准模式，最稳）；
 *   - 超时：单次事务 100ms，远大于 100kHz 下 1 字节（约 90us）的耗时，只用于兜底总线挂死。
 *
 * 【ESP32-S3 硬件能力（见 ESP32-S3-WROOM-1U 规格书 I2C 章节）】
 *   - 主机模式支持 Repeated START，因此「写寄存器地址 + 重复起始 + 读数据」由硬件完成；
 *   - 硬件自动处理从机时钟拉伸（clock stretching），上层无需手工补等待；
 *   - glitch_ignore_cnt=7 用于滤除总线毛刺（约 7 个 APB 周期）。
 * ========================================================================== */
#define HAL_I2C_PORT        0             /* 使用的 I2C 控制器编号（I2C_NUM_0） */
#define HAL_I2C_SCL_GPIO    GPIO_NUM_41   /* SCL 引脚，TODO: 待硬件确认 */
#define HAL_I2C_SDA_GPIO    GPIO_NUM_42   /* SDA 引脚，TODO: 待硬件确认 */
#define HAL_I2C_CLK_HZ      100000        /* 总线速率 100kHz（IP2366 建议 100k~200k） */
#define HAL_I2C_TIMEOUT_MS  100           /* 单次事务超时（ms），仅兜底总线异常 */

/**
 * @brief 初始化 I2C 主机总线（幂等，可重复调用）
 *
 * 内部动作：创建主机总线（I2C_NUM_0，SCL/SDA 取自本文件宏，内部上拉使能），
 *          并把已缓存的从机句柄表清零。
 * 失败时不会留下半初始化状态（s_bus 会被复位为 NULL），可以安全重试。
 *
 * @return ESP_OK 成功（或已经初始化过）；其他为 ESP-IDF I2C 错误码
 */
esp_err_t hal_i2c_init(void);

/**
 * @brief 释放 I2C 总线及其挂载的所有从机设备句柄
 *
 * 用于休眠/重启总线/切换引脚等场景。释放后再调用任意读写接口会自动重新 init。
 *
 * @return ESP_OK 成功（或本来就没初始化）；其他为 ESP-IDF I2C 错误码
 */
esp_err_t hal_i2c_deinit(void);

/**
 * @brief 探测指定地址上是否存在从设备（只发地址帧，不做任何读写）
 *
 * 典型用途：上电时判断电量计 / EEPROM 是否焊好、是否在线。
 *
 * @param addr 7 位从机地址（不含读写位），如 IP2366 传 0x75
 *
 * @return ESP_OK 有设备应答；
 *         ESP_ERR_NOT_FOUND 无应答（未焊/未上电/地址错）；
 *         ESP_FAIL / ESP_ERR_TIMEOUT 总线异常
 */
esp_err_t hal_i2c_probe(uint8_t addr);

/**
 * @brief 向从机连续写数据（START → addr+W → data... → STOP）
 *
 * 用于「写寄存器」场景时，data 的第 0 个字节应为寄存器地址，
 * 后续字节为要写入的值（具体格式由芯片手册决定，本层不解释内容）。
 *
 * @param addr 7 位从机地址（不含读写位）
 * @param data 待写缓冲区，不能为 NULL
 * @param len  字节数，必须 > 0（上限受 I2C 驱动 fifo 限制）
 *
 * @return ESP_OK 成功；ESP_ERR_INVALID_ARG 参数非法；其他为总线错误
 */
esp_err_t hal_i2c_write(uint8_t addr, const uint8_t *data, size_t len);

/**
 * @brief 从从机连续读数据（START → addr+R → data... → STOP）
 *
 * 注意：这是「纯读」，不会先写寄存器地址。
 * 需要「读某寄存器」时必须使用 hal_i2c_write_read()。
 *
 * @param addr 7 位从机地址（不含读写位）
 * @param data 接收缓冲区，不能为 NULL
 * @param len  字节数，必须 > 0
 *
 * @return ESP_OK 成功；ESP_ERR_INVALID_ARG 参数非法；其他为总线错误
 */
esp_err_t hal_i2c_read(uint8_t addr, uint8_t *data, size_t len);

/**
 * @brief 先写后读（写寄存器地址 → Repeated START → 读数据），寄存器读取的标准方式
 *
 * 时序（以 IP2366 读 1 字节为例，wr_len=1，rd_len=1）：
 *   START → 0xEA(addr+W) → reg → Repeated START → 0xEB(addr+R) → data → STOP
 * ESP32-S3 的 I2C 外设硬件支持 Repeated START 与时钟拉伸，整段连续完成，
 * 中途不会释放总线，因此符合 IP2366 手册的「读操作不可被其他事务插入」要求。
 *
 * @param addr    7 位从机地址（不含读写位）
 * @param wr_data 先写出的数据（通常是 1 字节寄存器地址），不能为 NULL
 * @param wr_len  写出字节数，必须 > 0
 * @param rd_data 读回缓冲区，不能为 NULL
 * @param rd_len  读回字节数，必须 > 0
 *
 * @return ESP_OK 成功；ESP_ERR_INVALID_ARG 参数非法；其他为总线错误（无应答/超时等）
 */
esp_err_t hal_i2c_write_read(uint8_t addr,
                             const uint8_t *wr_data,
                             size_t wr_len,
                             uint8_t *rd_data,
                             size_t rd_len);

#ifdef __cplusplus
}
#endif

#endif /* HAL_I2C_H */
