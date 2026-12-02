#include "bsp_relay.h"
#include "driver/gpio.h"

static bool s_state = false;

void relay_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << RELAY_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&io);
    relay_off();
}

void relay_on(void)
{
    gpio_set_level(RELAY_GPIO, 1);
    s_state = true;
}

void relay_off(void)
{
    gpio_set_level(RELAY_GPIO, 0);
    s_state = false;
}

bool relay_is_on(void)
{
    return s_state;
}