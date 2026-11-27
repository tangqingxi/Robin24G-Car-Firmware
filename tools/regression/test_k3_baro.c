#include <stdio.h>
#include "K3Baro.h"
int main(void)
{
	K3Baro_Init();
	for (int i = 0; i < 8; i++)
		K3Baro_Add(i * 5, 1000000u + i * 120000u, i + 1);
	s32 h, vz; u8 ok;
	K3Baro_Get(1000000u + 7 * 120000u, &h, &vz, &ok);
	printf("h_q16=%d vz_q16=%d ok=%d\n", h, vz, ok);
	return (ok && h == 2293 && vz > 60000 && vz < 70000) ? 0 : 1;
}
