#include <stdio.h>
#include "AltHold.h"

int main(void)
{
	AltHold a;
	s32 out;
	AltHold_Init(&a);
	AltHold_SetBasePwm(&a, 166);
	out = AltHold_Update(&a, 1, 1, 1, 1, 1000, 0, -53);
	printf("entry out=%d mode=%u state=%u lock=%u\n", out, a.mode,
		   a.stick_state, a.height_locked);
	if (out != -53 || a.mode != ALT_HOLD_ACTIVE || a.stick_state != 0) return 1;
	// 推杆上升：目标垂速向上，输出加推力。
	out = AltHold_Update(&a, 0, 1, 1, 1, 1000, 0, 150);
	printf("up state=%u tvz=%d out=%d\n", a.stick_state, a.target_vz_q16, out);
	if (a.stick_state != 1 || a.target_vz_q16 >= 0 || out <= -53) return 1;
	// 回中：先刹车，不立即锁高。
	out = AltHold_Update(&a, 0, 1, 1, 1, 800, -6000, 0);
	printf("brake state=%u tvz=%d th=%d out=%d\n", a.stick_state,
		   a.target_vz_q16, a.target_h_q16, out);
	if (a.stick_state != 2 || a.target_vz_q16 != 0 || a.target_h_q16 != 0) return 1;
	// 垂速接近零后锁一次高度。
	out = AltHold_Update(&a, 0, 1, 1, 1, 800, 0, 0);
	printf("lock state=%u th=%d out=%d\n", a.stick_state, a.target_h_q16, out);
	if (a.stick_state != 0 || a.target_h_q16 != 800 || !a.height_locked) return 1;
	// 下拉：旧高度目标解除，速度环直接跟踪负向杆。
	out = AltHold_Update(&a, 0, 1, 1, 1, 1200, 0, -150);
	printf("down state=%u tvz=%d th=%d out=%d\n", a.stick_state,
		   a.target_vz_q16, a.target_h_q16, out);
	if (a.stick_state != 1 || a.target_vz_q16 <= 0 || a.target_h_q16 != 0 || out >= -53) return 1;
	// 回中并锁新高度。
	(void)AltHold_Update(&a, 0, 1, 1, 1, 1200, -6000, 0);
	out = AltHold_Update(&a, 0, 1, 1, 1, 1200, 0, 0);
	printf("relock state=%u th=%d out=%d\n", a.stick_state, a.target_h_q16, out);
	if (a.stick_state != 0 || a.target_h_q16 != 1200) return 1;
	// 再按 K3 交回。
	(void)AltHold_Update(&a, 1, 1, 1, 1, 1200, 0, 0);
	if (a.mode != ALT_HOLD_RETURN) return 1;
	for (int i = 0; i < 100 && a.mode == ALT_HOLD_RETURN; i++)
		out = AltHold_Update(&a, 0, 1, 1, 1, 1200, 0, 0);
	if (a.mode != ALT_HOLD_OFF) return 1;
	printf("PASS PX4 mode: speed, brake, lock, down, relock, manual\n");
	return 0;
}
