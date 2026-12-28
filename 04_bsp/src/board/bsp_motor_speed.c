/**
 * @file bsp_motor_speed.c
 * @brief 电机转速脉冲采集实现（驱动板 Signal -> BOARD_MOTOR_SPEED_GPIO）
 */

#include "bsp_motor_speed.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#undef TAG
#define TAG "MOTOR_SPD"

/* 累计脉冲数：仅 ISR 递增，任务侧只读（32 位对齐读写原子，无需清零） */
static volatile uint32_t s_pulse_total = 0;

#if !MOTOR_SPEED_GPIO_TEST
static void IRAM_ATTR motor_speed_isr(void *arg)
{
    (void)arg;
    s_pulse_total++;
}
#endif

#if MOTOR_SPEED_GPIO_TEST
/* 连接测试：输出方波，每 5s 翻转一次电平 */
static void motor_speed_gpio_test_task(void *arg)
{
    (void)arg;
    int level = 0;

    while (1)
    {
        level = !level;
        gpio_set_level(BOARD_MOTOR_SPEED_GPIO, level);
        ESP_LOGI(TAG, "GPIO%d TEST level=%d (period %d ms)",
                 (int)BOARD_MOTOR_SPEED_GPIO, level, MOTOR_SPEED_TEST_PERIOD_MS);
        vTaskDelay(pdMS_TO_TICKS(MOTOR_SPEED_TEST_PERIOD_MS));
    }
}
#endif

void motor_speed_sensor_init(void)
{
    /* GPIO43 启动后默认是 UART0 TX：先复位为普通 GPIO */
    gpio_reset_pin(BOARD_MOTOR_SPEED_GPIO);

#if MOTOR_SPEED_GPIO_TEST
    gpio_config_t test_conf = {
        .pin_bit_mask = 1ULL << BOARD_MOTOR_SPEED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&test_conf));
    gpio_set_level(BOARD_MOTOR_SPEED_GPIO, 0);

    ESP_LOGI(TAG, "GPIO%d TEST MODE: output, toggle every %d ms",
             (int)BOARD_MOTOR_SPEED_GPIO, MOTOR_SPEED_TEST_PERIOD_MS);
    xTaskCreate(motor_speed_gpio_test_task, "spd_gpio_test", 2048, NULL, 3, NULL);
    return;
#else
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << BOARD_MOTOR_SPEED_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE, /* Signal 若为开漏/集电极开路，靠内部上拉 */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = MOTOR_SPEED_INTR_TYPE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    /* sensor_init() 已用 ESP_INTR_FLAG_IRAM 装过 ISR 服务，直接挂中断即可；
     * 若单独调用（服务未装）则返回 INVALID_STATE，再补装一次 */
    esp_err_t err = gpio_isr_handler_add(BOARD_MOTOR_SPEED_GPIO, motor_speed_isr, NULL);
    if (err == ESP_ERR_INVALID_STATE)
    {
        gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
        err = gpio_isr_handler_add(BOARD_MOTOR_SPEED_GPIO, motor_speed_isr, NULL);
    }
    if (err != ESP_OK)
        ESP_LOGE(TAG, "isr handler add failed: %d", err);

    s_pulse_total = 0;

    ESP_LOGI(TAG, "motor speed sensor init: GPIO%d, %d pulse/rev, level=%d",
             (int)BOARD_MOTOR_SPEED_GPIO, MOTOR_SPEED_PULSES_PER_REV,
             gpio_get_level(BOARD_MOTOR_SPEED_GPIO));
#endif
}

uint32_t motor_speed_get_total_pulses(void)
{
    return s_pulse_total;
}

uint32_t motor_speed_pulses_to_pps(uint32_t pulses, uint32_t elapsed_ms)
{
    if (elapsed_ms == 0)
        return 0;
    return (uint32_t)(((uint64_t)pulses * 1000ULL) / elapsed_ms);
}

float motor_speed_pulses_to_rpm(uint32_t pulses, uint32_t elapsed_ms)
{
    if (elapsed_ms == 0)
        return 0.0f;
    /* RPM = pulses × 60000 / (elapsed_ms × 每转脉冲数)，浮点除法保留小数 */
    return ((float)pulses * 60000.0f) /
           ((float)elapsed_ms * (float)MOTOR_SPEED_PULSES_PER_REV);
}
