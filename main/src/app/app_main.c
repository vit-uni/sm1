#include "common.h"
#include "app_init.h"
#include "motor_boost.h"
#include "ir_safety.h"

#undef TAG
#define TAG "APP_MAIN"

void app_main(void)
{
    app_init_all();
    app_start_tasks();
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "系统已启动，蓝牙已开启");
    ESP_LOGI(TAG, "========================================");

    while (1)
    {
        motor_boost_status_t st;
        motor_boost_get_status(&st);
        ESP_LOGI(TAG, "rpm=%.1f pwm=%u I=%.3fA run=%d",
                 st.actual_rpm, st.current_pwm, st.current_a, st.is_running);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}