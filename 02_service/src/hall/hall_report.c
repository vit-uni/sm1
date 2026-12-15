/**
 * @file hall_report.c
 * @brief 霍尔脉冲蓝牙上报（调试/验证用）
 *
 * 每 500ms 通过 BLE 通知发送：
 *   HALL:<累计脉冲> DIR:<F/R/-> RPM:<转速>
 */

#include "hall_report.h"

#include "bsp_sensor.h"
#include "common.h"
#include "middleware_gatt_svc.h"

#include "esp_log.h"

#undef TAG
#define TAG "HALL_RPT"

static void hall_report_task(void *arg)
{
    (void)arg;

    while (1)
    {
        int32_t count = sensor_get_count();
        hall_direction_t dir = sensor_get_direction();
        float rpm = sensor_get_rpm();

        char dir_ch = '-';
        if (dir == HALL_DIR_FORWARD)
            dir_ch = 'F';
        else if (dir == HALL_DIR_REVERSE)
            dir_ch = 'R';

        char msg[48];
        int n = snprintf(msg, sizeof(msg), "HALL:%ld DIR:%c RPM:%.1f",
                         (long)count, dir_ch, rpm);

        send_notification(current_conn_handle, (uint8_t *)msg, (uint16_t)n);
        ESP_LOGD(TAG, "%s", msg);

        vTaskDelay(pdMS_TO_TICKS(HALL_REPORT_PERIOD_MS));
    }
}

void hall_report_init(void)
{
    ESP_LOGI(TAG, "hall report task starting, period=%d ms", HALL_REPORT_PERIOD_MS);
    xTaskCreate(hall_report_task, "hall_report", 3072, NULL, 3, NULL);
}
