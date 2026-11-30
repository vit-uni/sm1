#ifndef DEVICE_FUEL_GAUGE_H
#define DEVICE_FUEL_GAUGE_H

#include <stdint.h>

/*
 * 电量计芯片设备驱动：封装具体 IIC 寄存器访问。
 * 禁止在此实现 SOC 算法或充电状态机（属于 service/battery_service）。
 */
int fuel_gauge_init(void);
int fuel_gauge_read_raw_soc(uint16_t *raw_soc);
int fuel_gauge_read_register(uint8_t reg, uint8_t *value);

#endif
