#include "app_key.h"
#include "common.h"
#include "key.h"
#include "led.h"
#include "beep.h"
#include "relay.h"
#include "app_ws2812.h"

#undef TAG
#define TAG "APP_KEY"

void app_key_task(void *param)
{
    static bool relay_state = false;
    static bool led_state = false;

    while (1)
    {
        if (key_power_pressed())
        {
            relay_state = !relay_state;
            if (relay_state)
            {
                relay_on();
                beep_play_twinkle();
                if (led_state)
                    led_on();
                ESP_LOGI(TAG, "KEY_POWER: relay ON");
            }
            else
            {
                relay_off();
                led_state = false;
                led_off();
                beep_play_poweroff();
                ESP_LOGI(TAG, "KEY_POWER: relay OFF");
            }
        }

        if (key_led_pressed())
        {
            if (relay_state)
            {
                led_next_brightness();
                led_state = led_is_on();
                ESP_LOGI(TAG, "KEY_LED: brightness changed");
            }
        }

        if (key_rgb_pressed())
        {
            app_ws2812_next_state();
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}