#include <stdio.h>
#include "VerticalFilter.h"

#define Q16 65536

static int abs_i(s32 v) { return v < 0 ? -v : v; }

int main(void)
{
	VerticalFilter f;
	s32 h0, h1, vz;
	int fail = 0;

	// 静止：az=0，状态不动。
	VerticalFilter_Init(&f, 1000);
	VerticalFilter_Az(&f, 0, 0xFFFFF000u);
	VerticalFilter_Az(&f, 0, 0x1000u); // tick 回绕，dt 约 5 ms
	if (abs_i(f.h_q16 - 1000) > 1 || abs_i(f.vz_q16) > 1) {
		puts("FAIL static"); fail = 1;
	}
	// 向下 1 m/s²：h、vz 都为正。
	VerticalFilter_Init(&f, 0);
	VerticalFilter_Az(&f, Q16, 1000);
	VerticalFilter_Az(&f, Q16, 121000); // 5 ms
	VerticalFilter_Az(&f, Q16, 241000); // 第二个 5 ms，检查小增量保留
	if (!(f.vz_q16 > 0 && f.h_q16 > 0)) { puts("FAIL down sign"); fail = 1; }
	// 向上 1 m/s²：h、vz 都为负。
	VerticalFilter_Init(&f, 0);
	VerticalFilter_Az(&f, -Q16, 1000);
	VerticalFilter_Az(&f, -Q16, 121000);
	VerticalFilter_Az(&f, -Q16, 241000);
	if (!(f.vz_q16 < 0 && f.h_q16 < 0)) { puts("FAIL up sign"); fail = 1; }
	// 重复 HB 只修正一次。
	VerticalFilter_Init(&f, 0);
	VerticalFilter_Hb(&f, Q16, 7, 1000);
	h0 = f.h_q16; vz = f.vz_q16;
	if (VerticalFilter_Hb(&f, Q16, 7, 2000) || f.h_q16 != h0 || f.vz_q16 != vz) {
		puts("FAIL duplicate hb"); fail = 1;
	}
	// 超过 100 ms 不积分，并标记 gap。
	VerticalFilter_Az(&f, 0, 1000);
	h1 = f.h_q16;
	if (VerticalFilter_Az(&f, Q16, 1000 + 2400001) != 0 || f.gap != 1
		|| f.h_q16 != h1) {
		puts("FAIL long gap"); fail = 1;
	}
	puts(fail ? "FAIL vertical filter" : "PASS vertical filter: static, signs, duplicate, gap, wrap");
	return fail ? 1 : 0;
}
