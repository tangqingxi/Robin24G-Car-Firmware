#include <stdio.h>
#include "AltHold.h"

static int check(int cond, const char *msg)
{
	if (!cond) printf("FAIL %s\n", msg);
	return cond;
}

int main(void)
{
	AltHold a;
	s32 base = 300, held, moved, out;

	AltHold_Init(&a);
	if (!check(AltHold_Update(&a, 1, 1, 1, 1, 0, 0, base) == base,
			   "enter return")) return 1;
	if (!check(a.mode == ALT_HOLD_ACTIVE, "enter mode")) return 1;
	(void)AltHold_Update(&a, 0, 1, 1, 1, 65536 / 2, 0, base);
	held = AltHold_Update(&a, 0, 1, 1, 1, 65536 / 2, 0, base);
	moved = base + 300;
	out = AltHold_Update(&a, 0, 1, 1, 1, 65536 / 2, 0, moved);
	if (!check(a.mode == ALT_HOLD_ACTIVE && a.target_h_q16 == 0 && out < moved,
			   "stick ignored")) return 1;
	held = out;
	out = AltHold_Update(&a, 1, 1, 1, 1, 65536 / 2, 0, moved);
	if (!check(a.mode == ALT_HOLD_RETURN && out == held,
			   "second key starts return")) return 1;
	for (int i = 0; i < 1000 && a.mode == ALT_HOLD_RETURN; i++)
		out = AltHold_Update(&a, 0, 1, 1, 1, 65536 / 2, 0, moved);
	if (!check(a.mode == ALT_HOLD_OFF && out == moved,
			   "return reaches manual")) return 1;

	AltHold_Init(&a);
	(void)AltHold_Update(&a, 1, 1, 1, 1, 0, 0, base);
	held = AltHold_Update(&a, 0, 1, 1, 1, 65536 / 2, 0, base);
	out = AltHold_Update(&a, 0, 1, 1, 0, 65536 / 2, 0, moved);
	if (!check(a.mode == ALT_HOLD_RETURN && out == held,
			   "alt invalid starts return")) return 1;
	out = AltHold_Update(&a, 0, 0, 1, 0, 65536 / 2, 0, moved);
	if (!check(a.mode == ALT_HOLD_OFF && out == moved,
			   "disarmed immediate manual")) return 1;

	printf("PASS K3 handover: stick ignored, second key/alt-invalid smooth, disarm manual\n");
	return 0;
}
