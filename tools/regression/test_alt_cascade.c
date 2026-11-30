#include <stdio.h>
#include "AltHold.h"

int main(void)
{
	AltHold a;
	s32 out;
	AltHold_Init(&a);
	AltHold_SetBasePwm(&a, 166);
	// 切入：目标高度 0，首拍保持当前油门。
	out = AltHold_Update(&a, 1, 1, 1, 1, 0, 0, -53);
	if (out != -53 || a.mode != ALT_HOLD_ACTIVE) return 1;
	// 低 10 cm，垂速 0：应加推力。
	for (int i = 0; i < 60; i++)
		out = AltHold_Update(&a, 0, 1, 1, 1, 6554, 0, -53);
	printf("low out=%d trim=%d tvz=%d tacc=%d\n", out, a.trim,
		   a.target_vz_q16, a.target_acc_q16);
	if (out <= -53 || a.trim <= 0) return 1;
	// 同样低 10 cm，但已向上 0.20 m/s：应提前减推力。
	s32 high_out = out;
	for (int i = 0; i < 80; i++)
		out = AltHold_Update(&a, 0, 1, 1, 1, 6554, -13107, -53);
	printf("up out=%d trim=%d tvz=%d tacc=%d\n", out, a.trim,
		   a.target_vz_q16, a.target_acc_q16);
	if (out >= high_out) return 1;
	// 大幅低于目标：trim 越过 ±40，并在 PWM 上边界停住。
	AltHold b;
	AltHold_Init(&b);
	AltHold_SetBasePwm(&b, 166);
	(void)AltHold_Update(&b, 1, 1, 1, 1, 0, 0, -53);
	for (int i = 0; i < 500; i++)
		out = AltHold_Update(&b, 0, 1, 1, 1, 5 * 65536, 0, -53);
	printf("boundary up out=%d trim=%d\n", out, b.trim);
	if (b.trim <= 40 || out > 307) return 1;
	// 误差反向后应离开上边界。
	for (int i = 0; i < 500; i++)
		out = AltHold_Update(&b, 0, 1, 1, 1, -5 * 65536, 0, -53);
	printf("boundary down out=%d trim=%d\n", out, b.trim);
	if (b.trim >= -40 || out >= 307) return 1;
	// 再按 K3：进入交回，最终回到手动。
	(void)AltHold_Update(&a, 1, 1, 1, 1, 6554, 0, -53);
	if (a.mode != ALT_HOLD_RETURN) return 1;
	for (int i = 0; i < 100 && a.mode == ALT_HOLD_RETURN; i++)
		out = AltHold_Update(&a, 0, 1, 1, 1, 6554, 0, -53);
	printf("return out=%d mode=%u exit=%u\n", out, a.mode, a.exit_reason);
	if (a.mode != ALT_HOLD_OFF || out != -53) return 1;
	printf("PASS cascade P: low adds thrust, up reduces thrust, return manual\n");
	return 0;
}
