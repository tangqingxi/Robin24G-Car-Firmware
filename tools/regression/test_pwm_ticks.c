#include <stdio.h>
#include "PwmTicks.h"

int main(void)
{
	if (FlightPwmTicks(0xFFFFFFF0u, 0x00000020u) != 48u) return 1;
	if (FlightPwmTicks(100u, 150u) != 50u) return 1;
	if (FlightPwmTicks(0xFFFFFFFFu, 0u) != 1u) return 1;
	printf("PASS pwm ticks: wrap 48, normal 50, one tick wrap\n");
	return 0;
}
