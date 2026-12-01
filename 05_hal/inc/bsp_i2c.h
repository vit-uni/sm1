#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stddef.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 通用 I2C 总线封装（05_hal）。
 *
 * 当前引脚为占位定义，等硬件工程师确认原理图后只改这里：
 *   BSP_I2C_SCL_GPIO / BSP_I2C_SDA_GPIO
 *
 * 注意：05_hal 不允许 include 04_bsp 的 bat_hw.h，避免 HAL 反向依赖 BSP。
 */
#define BSP_I2C_PORT        0             /* I2C_NUM_0 */
#define BSP_I2C_SCL_GPIO    GPIO_NUM_41   /* TODO: 待硬件确认 */
#define BSP_I2C_SDA_GPIO    GPIO_NUM_42   /* TODO: 待硬件确认 */
#define BSP_I2C_CLK_HZ      100000        /* IP2366 建议 100k~200k */
#define BSP_I2C_TIMEOUT_MS  100

/**
 * @brief 初始化 I2C 主机总线（幂等，可重复调用）
 */
esp_err_t bsp_i2c_init(void);

/**
 * @brief 释放 I2C 总线及其挂载的设备
 */
esp_err_t bsp_i2c_deinit(void);

/**
 * @brief 探测指定 7 位地址是否存在从设备
 *
 * @param addr 7 位 I2C 地址（不含读写位）
 */
esp_err_t bsp_i2c_probe(uint8_t addr);

/**
 * @brief 向指定 7 位地址写数据
 */
esp_err_t bsp_i2c_write(uint8_t addr, const uint8_t *data, size_t len);

/**
 * @brief 从指定 7 位地址读数据
 */
esp_err_t bsp_i2c_read(uint8_t addr, uint8_t *data, size_t len);

/**
 * @brief 先写后读（重复起始条件），适合寄存器读取
 */
esp_err_t bsp_i2c_write_read(uint8_t addr,
                             const uint8_t *wr_data,
                             size_t wr_len,
                             uint8_t *rd_data,
                             size_t rd_len);

#ifdef __cplusplus
}
#endif

#endif /* BSP_I2C_H */
