/**
 * @file speed_report.c
 * @brief 电机转速蓝牙上报实现（每 1s 一帧 ASCII 通知）
 */

#include "speed_report.h"

#include "bsp_motor_speed.h"
#include "common.h"
#include "middleware_gatt_svc.h"

#include "esp_log.h"
#include "esp_timer.h"
#include <stdio.h>

#undef TAG
#define TAG "SPD_RPT"

static void speed_report_task(void *arg)
{
    (void)arg;

    int64_t last_us = esp_timer_get_time();
    uint32_t last_total = motor_speed_get_total_pulses();

    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(SPEED_REPORT_PERIOD_MS));

        int64_t now_us = esp_timer_get_time();
        uint32_t total = motor_speed_get_total_pulses();

        uint32_t elapsed_ms = (uint32_t)((now_us - last_us) / 1000);
        uint32_t pulses = total - last_total; /* 无符号差值，回绕安全 */

        last_us = now_us;
        last_total = total;

        if (elapsed_ms == 0)
            elapsed_ms = 1;

        uint32_t pps = motor_speed_pulses_to_pps(pulses, elapsed_ms);
        float rpm = motor_speed_pulses_to_rpm(pulses, elapsed_ms);

        /* CNT = 累计脉冲数，用于确认中断是否采到脉冲（排查硬件/电平用） */
        char msg[64];
        int n = snprintf(msg, sizeof(msg), "SPD:PPS:%lu RPM:%.1f CNT:%lu",
                         (unsigned long)pps, rpm, (unsigned long)total);

        send_notification(current_conn_handle, (uint8_t *)msg, (uint16_t)n);
        ESP_LOGD(TAG, "%s", msg);
    }
}

void speed_report_init(void)
{
    ESP_LOGI(TAG, "speed report task starting, period=%d ms, ppr=%d",
             SPEED_REPORT_PERIOD_MS, MOTOR_SPEED_PULSES_PER_REV);
    xTaskCreate(speed_report_task, "speed_report", 3072, NULL, 3, NULL);
}
