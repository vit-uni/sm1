/**
 * @file bsp_ir_safety.c
 * @brief 红外避障检测实现（只检测并上报，不直接停电机）
 */

#include "bsp_ir_safety.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#undef TAG
#define TAG "IR_SAFETY"

static volatile bool s_obstacle_detected = false;
static volatile int s_last_level = -1;
static volatile bool s_last_obstacle = false;

void ir_safety_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << BOARD_IR_SAFETY_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    s_last_level = gpio_get_level(BOARD_IR_SAFETY_GPIO);
    ESP_LOGI(TAG, "initialized, GPIO=%d, initial level=%d",
             (int)BOARD_IR_SAFETY_GPIO, s_last_level);
}

void ir_safety_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "task started");

    while (1)
    {
        int level = gpio_get_level(BOARD_IR_SAFETY_GPIO);

        if (level != s_last_level)
        {
            ESP_LOGI(TAG, "level changed: %d -> %d", s_last_level, level);
            s_last_level = level;
        }

        bool is_obstacle = (level == 1);
        if (is_obstacle && !s_last_obstacle)
        {
            s_obstacle_detected = true;
            ESP_LOGW(TAG, "Obstacle detected (level=1)");
        }
        else if (!is_obstacle)
        {
            s_obstacle_detected = false;
            if (s_last_obstacle)
            {
                ESP_LOGI(TAG, "Obstacle cleared (level=0)");
            }
        }
        s_last_obstacle = is_obstacle;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

bool ir_safety_is_obstacle(void)
{
    return s_obstacle_detected;
}
