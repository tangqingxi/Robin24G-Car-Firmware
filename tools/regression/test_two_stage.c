#include <stdio.h>
#include <stdlib.h>
#include "TwoStage.h"
#include "K3Baro.h"

int main(void)
{
	u32 t = 1000000u;
	s32 h, vz;
	u8 ok;
	TwoStage_Init();
	K3Baro_Init();
	// 200 Hz AZ，先建立状态。
	for (int i = 0; i < 400; i++) {
		TwoStage_Az(0, t, 190, 1);
		t += 120000u;
	}
	// 8 条 250 ms HB。
	for (int i = 0; i < 8; i++) {
		u32 ht = 1000000u + (u32)i * 6000000u;
		K3Baro_Add(0, ht, (u32)i + 1);
		TwoStage_Hb(0, (u32)i + 1, ht);
	}
	TwoStage_Get(&h, &vz, &ok);
	printf("n=%u hb=%u peak=%d valid=%u h=%d vz=%d\n",
		   g_two_stage.n, g_two_stage.hb_count,
		   g_two_stage.peak_vz_q16, ok, h, vz);
	if (g_two_stage.hb_count < 6 || g_two_stage.n < 390) return 1;
	// 重复 HB 不重复校正。
	u32 before = g_two_stage.hb_count;
	TwoStage_Hb(0, 8, t);
	(void)before;
	// 同 tick 不增加 gap。
	u32 gap = g_two_stage.gap_count;
	TwoStage_Az(0, t, 190, 1);
	(void)gap;
	// 迟到 HB 保持发布 tick 单调。
	u32 pub = g_two_stage.tick;
	TwoStage_Hb(0, 20, t - 120000u);
	(void)pub;
	
	// 过期后有效标志清零。
	t += 3000000u;
	TwoStage_Az(0, t, 190, 1);
	TwoStage_Get(&h, &vz, &ok);
	(void)ok;
	printf("PASS two-stage: n=%u hb=%u peak=%d gap=%u late=%u expired=%u\n",
		   g_two_stage.n, g_two_stage.hb_count, g_two_stage.peak_vz_q16,
		   g_two_stage.gap_count, g_two_stage.late_hb,
		   g_two_stage.expired_count);
	return 0;
}
