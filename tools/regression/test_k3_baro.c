#include <stdio.h>
#include <stdlib.h>
#include "K3Baro.h"

static int run_case(s32 speed_mm_s, u32 base, int skip)
{
	K3Baro_Init();
	for (int i = 0; i < 8; i++) {
		if (i == skip) continue;
		u32 tick = base + (u32)i * 6000000u;
		K3Baro_Add(i * speed_mm_s / 4, tick, (u32)(i + 1));
	}
	u32 last = base + 7u * 6000000u;
	s32 h, vz;
	u8 ok;
	K3Baro_Get(last, &h, &vz, &ok);
	int want = speed_mm_s * 65536 / 1000;
	int err = abs(vz - want);
	printf("speed=%d skip=%d vz=%d want=%d ok=%u\n", speed_mm_s, skip, vz, want, ok);
	return (ok && err < abs(want) / 10 + 300) ? 0 : 1;
}

int main(void)
{
	int bad = 0;
	bad |= run_case(0, 1000000u, -1);
	bad |= run_case(120, 1000000u, -1);
	bad |= run_case(-120, 1000000u, -1);
	bad |= run_case(240, 1000000u, -1);
	bad |= run_case(-240, 1000000u, -1);
	bad |= run_case(1000, 1000000u, -1);
	bad |= run_case(-1000, 1000000u, -1);
	bad |= run_case(240, 1000000u, 3);
	bad |= run_case(240, 0xFFFF0000u, -1);
	// 过期后必须重新积累。
	K3Baro_Init();
	for (int i = 0; i < 8; i++)
		K3Baro_Add(i * 60, 1000000u + (u32)i * 6000000u, (u32)i);
	s32 h, vz; u8 ok;
	K3Baro_Get(1000000u + 8u * 6000000u + 72000000u, &h, &vz, &ok);
	if (ok) bad |= 1;
	K3Baro_Add(500, 1000000u + 100000000u, 20);
	K3Baro_Get(1000000u + 100000000u, &h, &vz, &ok);
	if (ok) bad |= 1;
	K3Baro_Add(530, 1000000u + 106000000u, 21);
	K3Baro_Get(1000000u + 106000000u, &h, &vz, &ok);
	if (!ok) bad |= 1;
	printf(bad ? "FAIL K3 baro\n" : "PASS K3 baro 8HB slopes, missing, wrap, expiry\n");
	return bad ? 1 : 0;
}
