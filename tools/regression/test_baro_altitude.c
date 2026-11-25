#include <stdio.h>
#include <string.h>
#include "BaroAltitude.h"

static int check(BaroAltitude *a, s32 p, u32 tick, u32 seq, u32 now,
				 u8 valid, u8 want_valid, s32 want_hb, const char *name)
{
	BaroMeasureSample s;
	u8 got;

	memset(&s, 0, sizeof(s));
	s.pressure_01pa = p;
	s.tick = tick;
	s.sequence = seq;
	got = BaroAltitude_Update(a, &s, now, valid);
	if (got != want_valid || (want_valid && a->hb_mm != want_hb)) {
		printf("FAIL %s got_valid=%u hb=%ld want_valid=%u hb=%ld\n",
			   name, got, (long)a->hb_mm, want_valid, (long)want_hb);
		return 1;
	}
	return 0;
}

int main(void)
{
	BaroAltitude a;
	u32 i;
	int fail = 0;

	BaroAltitude_Init(&a);
	for (i = 1; i <= 8; i++) {
		fail |= check(&a, 1000, i * 24000u, i, i * 24000u,
					  1, 0, 0, "zero");
	}
	fail |= check(&a, 990, 9 * 24000u, 9, 9 * 24000u,
				  1, 1, -85, "normal");
	fail |= check(&a, 990, 10 * 24000u, 9, 10 * 24000u,
				  1, 0, 0, "duplicate");
	fail |= check(&a, 980, 11 * 24000u, 11, 11 * 24000u,
				  1, 1, -170, "missing-seq");
	fail |= check(&a, 970, 12 * 24000u, 12, 12 * 24000u + 2501u * 24000u,
				  1, 0, 0, "expired");
	fail |= check(&a, 970, 12 * 24000u, 12, 12 * 24000u,
				  0, 0, 0, "invalid-input");
	puts(fail ? "FAIL baro altitude" : "PASS baro altitude: zero, duplicate, missing, expired");
	return fail ? 1 : 0;
}
