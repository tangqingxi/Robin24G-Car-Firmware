#include <stdio.h>
#include "TwoStage.h"
#include "K3Baro.h"

static void run(s32 az, s32 *h, s32 *vz)
{
	TwoStage_Init();
	K3Baro_Init();
	TwoStage_Hb(0, 1, 1000000u);
	TwoStage_Az(az, 1000000u, 166, 1);
	TwoStage_Az(az, 1120000u, 166, 1);
	{ u8 ok; TwoStage_Get(h, vz, &ok); }
}

int main(void)
{
	s32 h, vz;
	run(65536, &h, &vz);
	printf("pos h=%d vz=%d\n", h, vz);
	run(-65536, &h, &vz);
	printf("neg h=%d vz=%d\n", h, vz);
	return 0;
}
