#include <stdio.h>
#include <string.h>
#include "AzHbLog.h"
#include "FlightConfig.h"

static char capture[1200];
static unsigned int used;

u8 UartTrySend(unsigned char *d, unsigned char n)
{
	if (used + n + 1 > sizeof(capture)) return 0;
	memcpy(capture + used, d, n);
	used += n;
	capture[used] = 0;
	return 1;
}

int main(void)
{
	u32 t = 1000u * FLIGHT_TICKS_PER_MS;

	AzHbLog_Init();
	AzHbLog_Az(t, 1, -12, 1, 1, 1);
	AzHbLog_Az(t + 5000, 2, 7, 1, 1, 1);
	AzHbLog_Hb(t + 10000, 1, -735, 1, 1);
	AzHbLog_Stats(t + 10000, 1000, 1200, 30000, 0, 1, 0);
	AzHbLog_Stats(t + 30000000, 1000, 1200, 30000, 0, 1, 0);
	fputs(capture, stdout);
	return 0;
}
