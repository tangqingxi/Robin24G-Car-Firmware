#include <stdio.h>
#include "AutoAlt.h"

static void step(s32 h, s32 vz, s32 manual, u8 alt)
{
	AutoAlt_Update(1, alt, h, vz, manual);
}

int main(void)
{
	AutoAlt_Init();
	AutoAlt_Update(1, 1, 0, 0, -53);
	if (g_auto_alt.state != 0 || g_auto_alt.out != -53) return 1;
	// 推过死区：起飞，杆控垂速向上。
	step(0, 0, 150, 1);
	step(0, 0, 150, 1);
	printf("takeoff state=%u tvz=%d out=%d\n", g_auto_alt.state,
		   g_auto_alt.target_vz_q16, g_auto_alt.out);
	if (g_auto_alt.state != 1 || g_auto_alt.target_vz_q16 >= 0) return 1;
	// 回中，垂速仍向上：先刹车，不锁高。
	step(500, -6000, 0, 1);
	if (g_auto_alt.state != 2 || g_auto_alt.target_h_q16 != 0) return 1;
	// 刹车指令归零且 vz 接近 0：只锁一次。
	for (int i = 0; i < 200; i++) step(800, 0, 0, 1);
	printf("lock state=%u th=%d locks=%u\n", g_auto_alt.state,
		   g_auto_alt.target_h_q16, g_auto_alt.lock_count);
	if (g_auto_alt.state != 3 || g_auto_alt.target_h_q16 != 800
		|| g_auto_alt.lock_count != 1) return 1;
	// 再次动杆：解除旧高度目标。
	step(800, 0, -150, 1);
	if (g_auto_alt.state != 1 || g_auto_alt.target_h_q16 != 0) return 1;
	// 回中并锁到新高度。
	step(1200, -6000, 0, 1);
	for (int i = 0; i < 200; i++) step(1200, 0, 0, 1);
	printf("relock state=%u th=%d locks=%u\n", g_auto_alt.state,
		   g_auto_alt.target_h_q16, g_auto_alt.lock_count);
	if (g_auto_alt.state != 3 || g_auto_alt.target_h_q16 != 1200
		|| g_auto_alt.lock_count != 2) return 1;
	// 估计失效：退出闭环，平滑回手动。
	u32 bad = g_auto_alt.invalid_count;
	AutoAlt_Update(1, 0, 1200, 0, -53);
	for (int i = 0; i < 200; i++) AutoAlt_Update(1, 0, 1200, 0, -53);
	printf("invalid count=%u state=%u out=%d\n", g_auto_alt.invalid_count,
		   g_auto_alt.state, g_auto_alt.out);
	if (g_auto_alt.state != 0
		|| g_auto_alt.out != -53) return 1;
	// 上锁后回地面。
	AutoAlt_Update(0, 1, 0, 0, -53);
	if (g_auto_alt.state != 0) return 1;
	// 满杆方向与积分：10 秒恒定 0.10 m/s 误差应积到约 0.30 m/s²。
	for (int dir = 0; dir < 2; dir++) {
		AutoAlt_Init();
		s32 cmd = dir ? -307 : 307;
		if (dir) AutoAlt_Update(1, 1, 0, 0, 307);
		AutoAlt_Update(1, 1, 0, 0, cmd);
		for (int i = 0; i < 2000; i++)
			AutoAlt_Update(1, 1, 0, 0, cmd);
		printf("integral dir=%d tvz=%d i=%d out=%d\n", dir,
			   g_auto_alt.target_vz_q16, g_auto_alt.i_q16, g_auto_alt.out);
		if (dir == 0) {
			if (g_auto_alt.target_vz_q16 != -6554) return 1;
			if (g_auto_alt.i_q16 > -18000 || g_auto_alt.i_q16 < -21000) return 1;
		} else {
			if (g_auto_alt.target_vz_q16 != 6554) return 1;
			if (g_auto_alt.i_q16 < 18000 || g_auto_alt.i_q16 > 21000) return 1;
		}
	}
	printf("PASS auto altitude: takeoff, brake, lock once, relock, invalid return\n");
	return 0;
}
