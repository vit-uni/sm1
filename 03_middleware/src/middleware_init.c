#include "middleware_init.h"
#include "middleware_ble_stack.h"
#include "esp_log.h"

static const char *TAG = "MIDDLEWARE_INIT";

void middleware_init(void)
{
    if (ble_stack_init() != 0)
    {
        ESP_LOGE(TAG, "ble_stack_init failed");
    }
}
