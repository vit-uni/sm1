#pragma once
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define RELAY_GPIO GPIO_NUM_40

    void relay_init(void);
    void relay_on(void);
    void relay_off(void);
    bool relay_is_on(void);

#ifdef __cplusplus
}
#endif