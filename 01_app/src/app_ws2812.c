#include "app_ws2812.h"
#include "common.h"
#include "bsp_ws2812.h"

#undef TAG
#define TAG "APP_WS2812"

static ws2812_state_t g_ws_state = WS2812_STATE_NORMAL;
static uint8_t g_ws_level = 3;

void app_ws2812_show_default(void)
{
    ws2812_show_state(g_ws_state, g_ws_level);
}

void app_ws2812_next_state(void)
{
    switch (g_ws_state)
    {
    case WS2812_STATE_NORMAL:
        g_ws_state = WS2812_STATE_CHARGING;
        break;
    case WS2812_STATE_CHARGING:
        g_ws_state = WS2812_STATE_FULL;
        break;
    case WS2812_STATE_FULL:
        g_ws_state = WS2812_STATE_ERROR;
        break;
    case WS2812_STATE_ERROR:
    default:
        g_ws_state = WS2812_STATE_NORMAL;
        break;
    }
    ws2812_show_state(g_ws_state, g_ws_level);
    ESP_LOGI(TAG, "WS2812 state -> %d", (int)g_ws_state);
}

void app_ws2812_blink_task(void *param)
{
    bool on = false;

    while (1)
    {
        if (g_ws_state == WS2812_STATE_CHARGING)
        {
            on = !on;
            if (on)
                ws2812_show_charging();
            else
                ws2812_clear();
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        else
        {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}