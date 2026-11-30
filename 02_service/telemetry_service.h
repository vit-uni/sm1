#ifndef SERVICE_TELEMETRY_SERVICE_H
#define SERVICE_TELEMETRY_SERVICE_H

#include <stdint.h>

/*
 * 遥测服务：订阅 battery_service 事件，组包后经 BLE 上报网页 APP。
 */
void telemetry_service_init(void);
void telemetry_service_publish_soc(uint8_t soc);

#endif
