#include <stdio.h>
#include <string.h>
#include "AzHbLog.h"
#include "FlightConfig.h"

static char capture[4096];
static unsigned int used;
static int busy;

u8 UartTrySend(unsigned char *d, unsigned char n)
{
	if (busy) return 0;
	if (used + n + 1 > sizeof(capture)) return 0;
	memcpy(capture + used, d, n);
	used += n;
	capture[used] = 0;
	return 1;
}

int main(void)
{
	u32 t = 1000u * FLIGHT_TICKS_PER_MS;
	int i;

	AzHbLog_Init();
	// 正常三帧：先发头，再发一帧；之后 Service 继续清队列。
	AzHbLog_Az(t, 1, -12, 1, 1, 1);
	AzHbLog_Service();
	AzHbLog_Az(t + 5000, 2, 7, 1, 1, 1);
	AzHbLog_Hb(t + 10000, 1, -735, 1, 1);
	AzHbLog_Stats(t + 10000, 1000, 1200, 30000, 0, 0, 0);
	AzHbLog_Service();
	AzHbLog_Service();
	AzHbLog_Service();

	// 串口忙：AZ 连续覆盖，HB/ST 保留待发。
	busy = 1;
	for (i = 0; i < 20; i++) {
		AzHbLog_Az(t + 20000 + i * 5000, 10 + i, i, 1, 1, 1);
	}
	AzHbLog_Hb(t + 150000, 2, -700, 1, 1);
	AzHbLog_Stats(t + 25000000, 1000, 1200, 30000, 0, 0, 0);
	AzHbLog_Service();
	busy = 0;
	// 清头后应先 HB、再 ST，最后 AZ。
	for (i = 0; i < 5; i++) AzHbLog_Service();
	fputs(capture, stdout);
	fprintf(stderr, "tx=%u az=%u hb=%u st=%u\n",
			AzHbLog_GetTxDrop(), AzHbLog_GetAzDrop(),
			AzHbLog_GetHbDrop(), AzHbLog_GetStDrop());
	return 0;
}
