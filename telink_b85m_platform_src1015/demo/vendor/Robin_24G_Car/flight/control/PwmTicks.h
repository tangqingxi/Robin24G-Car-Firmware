#ifndef FLIGHT_PWM_TICKS_H
#define FLIGHT_PWM_TICKS_H

#include <types.h>

// 两个无符号 tick 直接相减，tick 回绕时仍得到正确差值。
static inline u32 FlightPwmTicks(u32 start, u32 end)
{
	return end - start;
}

#endif
