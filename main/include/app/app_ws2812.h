#pragma once

#include "ws2812.h"

void app_ws2812_show_default(void);
void app_ws2812_next_state(void);
void app_ws2812_blink_task(void *param);