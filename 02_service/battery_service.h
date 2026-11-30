#ifndef SERVICE_BATTERY_SERVICE_H
#define SERVICE_BATTERY_SERVICE_H

#include <stdint.h>

typedef enum {
    BATTERY_EVENT_SOC_CHANGED = 0,
    BATTERY_EVENT_LOW,
    BATTERY_EVENT_CHARGING
} battery_event_t;

typedef void (*battery_event_handler_t)(battery_event_t event, uint8_t soc);

/*
 * 电池业务服务：滤波、SOC 估算、充放电状态机、低电阈值。
 * 只调用 device/fuel_gauge 与 device/adc_battery，不依赖 UI 或 BLE。
 */
void battery_service_init(void);
void battery_service_subscribe(battery_event_handler_t handler);
uint8_t battery_service_get_soc(void);

#endif
