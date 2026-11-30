#ifndef SERVICE_BLE_CMD_SERVICE_H
#define SERVICE_BLE_CMD_SERVICE_H

#include <stdint.h>

/*
 * 蓝牙命令服务：解析 APP/遥控器命令并映射为业务动作。
 * 由 BLE RX 队列消费者调用，禁止在 GATT 回调中执行。
 */
void ble_cmd_service_init(void);
void ble_cmd_service_on_packet(const uint8_t *data, uint16_t len);

#endif
