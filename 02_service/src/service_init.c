#include "service_init.h"
#include "motor_boost.h"
#include "fan_ntc.h"

void service_init(void)
{
    motor_boost_init();
    fan_ntc_init();
}
