#include <stdio.h>
#include "VerticalFilter.h"

#define Q16 65536

static int abs_i(s32 v) { return v < 0 ? -v : v; }

int main(void)
{
	VerticalFilter f;
	s32 h0, vz;
	u32 t;
	int fail = 0;
	int i;

	// 静止：az=0，状态不动。
	VerticalFilter_Init(&f, 1000);
	VerticalFilter_Az(&f, 0, 0xFFFFF000u);
	VerticalFilter_Az(&f, 0, 0x1000u); // tick 回绕，dt 约 5 ms
	if (abs_i(f.h_q16 - 1000) > 1 || abs_i(f.vz_q16) > 1) {
		puts("FAIL static"); fail = 1;
	}
	// 连续小加速度：单拍增量小于一个 Q16，余数必须累计。
	VerticalFilter_Init(&f, 0);
	VerticalFilter_Az(&f, 100, 0);
	for (i = 1; i <= 100; i++) {
		VerticalFilter_Az(&f, 100, (u32)i * 120000u);
	}
	if (!(f.vz_q16 > 0 && f.h_q16 > 0)) {
		printf("rem h=%ld vz=%ld hrem=%ld vrem=%ld\n",(long)f.h_q16,(long)f.vz_q16,(long)f.h_az_rem,(long)f.vz_az_rem); puts("FAIL remainder accumulation"); fail = 1;
	}
	// 向下 1 m/s²：h、vz 都为正。
	VerticalFilter_Init(&f, 0);
	VerticalFilter_Az(&f, Q16, 1000);
	VerticalFilter_Az(&f, Q16, 121000);
	VerticalFilter_Az(&f, Q16, 241000);
	if (!(f.vz_q16 > 0 && f.h_q16 > 0)) { puts("FAIL down sign"); fail = 1; }
	// 向上 1 m/s²：h、vz 都为负。
	VerticalFilter_Init(&f, 0);
	VerticalFilter_Az(&f, -Q16, 1000);
	VerticalFilter_Az(&f, -Q16, 121000);
	VerticalFilter_Az(&f, -Q16, 241000);
	if (!(f.vz_q16 < 0 && f.h_q16 < 0)) { puts("FAIL up sign"); fail = 1; }
	// HB 落在两个 AZ 之间：修正后 last_tick 应在 HB 时刻，下一 AZ 再走剩余时间。
	VerticalFilter_Init(&f, 0);
	VerticalFilter_Az(&f, 0, 1000);
	VerticalFilter_Hb(&f, Q16, 7, 60000);
	if (f.last_tick != 60000u) { puts("FAIL hb tick"); fail = 1; }
	VerticalFilter_Az(&f, 0, 121000);
	if (f.last_tick != 121000u) { puts("FAIL post-hb az tick"); fail = 1; }
	// 重复 HB 只修正一次。
	h0 = f.h_q16; vz = f.vz_q16;
	if (VerticalFilter_Hb(&f, Q16, 7, 121000) || f.h_q16 != h0 || f.vz_q16 != vz) {
		puts("FAIL duplicate hb"); fail = 1;
	}
	// 超过 100 ms 不积分，并标记 gap。
	VerticalFilter_Az(&f, 0, 121000);
	h0 = f.h_q16;
	if (VerticalFilter_Az(&f, Q16, 121000 + 2400001) != 0 || f.gap != 1
		|| f.h_q16 != h0) {
		puts("FAIL long gap"); fail = 1;
	}
	// HB 与 AZ 交错时也处理 tick 回绕。
	VerticalFilter_Init(&f, 0);
	VerticalFilter_Az(&f, 0, 0xFFFFF000u);
	VerticalFilter_Hb(&f, 0, 9, 0x500u);
	VerticalFilter_Az(&f, 0, 0x1000u);
	if (f.last_tick != 0x1000u || f.gap) {
		puts("FAIL interleave wrap"); fail = 1;
	}
	puts(fail ? "FAIL vertical filter"
		 : "PASS vertical filter: remainder, wide, late, interleave, signs, duplicate, gap, wrap");
	return fail ? 1 : 0;
}
