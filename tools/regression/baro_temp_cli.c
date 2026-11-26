#include <stdio.h>
#include "BaroFixed.h"
#include "BaroFixed.c"

u8 LPC2623_ReadCalibration(u8 *b, u8 *c) { (void)b; (void)c; return 0; }

int main(void)
{
	BaroFixedCal_t c;
	long p, t;
	s32 out;

	BaroFixed_TestSetV4Cal(&c);
	while (scanf("%ld %ld", &p, &t) == 2) {
		if (BaroFixed_Compensate01Pa((s32)p, (s32)t, &c, &out) == BARO_FIXED_OK)
			printf("%ld\n", (long)out);
		else
			printf("0\n");
	}
	return 0;
}
