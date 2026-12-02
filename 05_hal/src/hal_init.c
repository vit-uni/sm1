#include "hal_init.h"

#include "hal_i2c.h"
#include "esp_log.h"

#undef TAG
#define TAG "HAL_INIT"

void hal_init(void)
{
    esp_err_t ret = hal_i2c_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C init failed: %s", esp_err_to_name(ret));
    }

    /* TODO: 依次初始化 GPIO / ADC / LEDC / SPI。 */
}
