/*
 * K3 纯气压定高候选控制单元回归（主机侧）。
 *
 * 覆盖：切入条件、非中位油门和有垂速时按键、首拍输出不跳变、目标高度只锁
 * 一次、向上为正的正反修正方向、修正限幅与每拍限速、第二次按键和气压失效
 * 平滑交回、上锁退出。所有代码注释使用中文。
 */
#include <stdio.h>
#include "K3Hold.h"
#include "FlightTuning.h"

volatile unsigned char uart_send_end = 1;
unsigned char UartTrySend(unsigned char *d, unsigned char n)
{
	(void)d;
	(void)n;
	return 1;
}

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

int main(void)
{
	K3Hold a;
	s32 out;

	/* 切入条件逐项拒绝。 */
	K3Hold_Init(&a);
	if (K3Hold_Update(&a, 1, 0, 1, 1, 1, 0, 0, 0) != 0
		|| a.mode != K3_HOLD_OFF
		|| a.reject_reason != K3_HOLD_REJECT_NOT_ARMED)
		return fail("not armed");
	K3Hold_Init(&a);
	if (K3Hold_Update(&a, 1, 1, 0, 1, 1, 0, 0, 0) != 0
		|| a.mode != K3_HOLD_OFF || a.reject_reason != K3_HOLD_REJECT_RC)
		return fail("rc invalid");
	K3Hold_Init(&a);
	if (K3Hold_Update(&a, 1, 1, 1, 0, 1, 0, 0, 0) != 0
		|| a.mode != K3_HOLD_OFF || a.reject_reason != K3_HOLD_REJECT_ATT)
		return fail("att not ready");
	K3Hold_Init(&a);
	if (K3Hold_Update(&a, 1, 1, 1, 1, 0, 0, 0, 0) != 0
		|| a.mode != K3_HOLD_OFF || a.reject_reason != K3_HOLD_REJECT_BARO)
		return fail("baro not ready");

	/* 非中位油门（150）且有向上垂速 0.2 m/s：仍应切入，首拍输出等于手动。 */
	K3Hold_Init(&a);
	out = K3Hold_Update(&a, 1, 1, 1, 1, 1, 1200, 13107, 150);
	if (a.mode != K3_HOLD_ACTIVE || out != 150
		|| a.target_h_q16 != 1200 || a.base_throttle != 150
		|| a.trim != 0)
		return fail("entry non-center throttle / vz");
	printf("entry out=%d target=%d\n", out, a.target_h_q16);

	/* 目标高度只锁一次：后续高度变化不改变目标。 */
	(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 9000, 13107, 150);
	if (a.target_h_q16 != 1200) return fail("target relocked");

	/* 低于目标 10 cm：h 比目标小 6554，应加推力。 */
	{
		s32 base_out = a.req_throttle;
		for (int i = 0; i < 20; i++)
			out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 1200 - 6554, 0, 150);
		printf("low out=%d trim=%d\n", out, a.trim);
		if (out <= base_out || a.trim <= 0) return fail("low adds thrust");
		if (out != 150 + a.trim) return fail("output not base+trim");
	}

	/* 高于目标 10 cm：应减推力。 */
	{
		s32 base_out;
		for (int i = 0; i < 40; i++)
			(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 1200 + 6554, 0, 150);
		base_out = 150 + a.trim;
		printf("high out=%d trim=%d\n", base_out, a.trim);
		if (a.trim >= 0) return fail("high reduces thrust");
	}

	/* 大幅低于目标：修正限幅 ±40，且每拍只走 1 个单位。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	out = K3Hold_Update(&a, 0, 1, 1, 1, 1, -5 * 65536, 0, 0);
	if (out != 1 || a.trim != 1) return fail("trim step");
	for (int i = 0; i < 100; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, -5 * 65536, 0, 0);
	printf("limit out=%d trim=%d\n", out, a.trim);
	if (a.trim != C_K3_HOLD_TRIM_LIMIT) return fail("trim limit");

	/* 第二次按键：立即停止修正，按 RETURN_STEP 平滑交回手动。 */
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, -5 * 65536, 0, 0);
	if (a.mode != K3_HOLD_RETURN
		|| a.exit_reason != K3_HOLD_EXIT_SECOND_KEY || a.trim != 0)
		return fail("second key return");
	for (int i = 0; i < 100 && a.mode == K3_HOLD_RETURN; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, -5 * 65536, 0, 0);
	printf("return out=%d mode=%u\n", out, a.mode);
	if (a.mode != K3_HOLD_OFF || out != 0) return fail("return to manual");

	/* 气压失效：同样立即停止修正并交回。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (int i = 0; i < 10; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, -6554, 0, 0);
	out = K3Hold_Update(&a, 0, 1, 1, 1, 0, -6554, 0, 0);
	if (a.mode != K3_HOLD_RETURN
		|| a.exit_reason != K3_HOLD_EXIT_BARO_INVALID || a.trim != 0)
		return fail("baro invalid return");
	(void)out;

	/* 上锁：直接退出，不再保持修正。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	out = K3Hold_Update(&a, 0, 0, 1, 1, 1, 0, 0, 0);
	if (a.mode != K3_HOLD_OFF || a.exit_reason != K3_HOLD_EXIT_DISARMED)
		return fail("disarm exit");

	printf("PASS k3 hold: entry, non-center/vz, lock once, dir, limit, return\n");
	return 0;
}
