/*
 * K3 P–PI 串级定高候选控制律回归（主机侧）。
 *
 * 覆盖：首拍不跳变、正负高度误差分别达到上升/下降目标垂速上限、
 * 小偏差按比例、实际下降过快加推力、实际上升过快减推力、
 * 小修正不被定点取整吞掉、修正限幅、第二次按键/气压失效/上锁退出，
 * 以及垂速积分方向、1 秒积分量、PWM/修正限幅抗饱和和重新切入清零。
 * 所有代码注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "K3Hold.h"
#include "FlightTuning.h"

#if !C_BARO64_K3_CASCADE
#error "本回归必须用 -DC_BARO64_K3_CASCADE=1 构建"
#endif
#if C_BARO64_K3_HEIGHT_TAU_MS != 3000
#error "串级候选高度低通必须为 3000 ms"
#endif
#if C_BARO64_VZ_TAU_MS != 2000
#error "串级候选垂速低通必须为 2000 ms"
#endif

volatile unsigned char uart_send_end = 1;
static char g_frame[200];
static int g_have_frame;

unsigned char UartTrySend(unsigned char *d, unsigned char n)
{
	if (n < sizeof(g_frame)) {
		memcpy(g_frame, d, n);
		g_frame[n] = 0;
		g_have_frame = 1;
	}
	return 1;
}

#define VZ_UP_Q16 \
	((s32)(((s32)C_K3_HOLD_VZ_UP_MM_S * 65536 + 500) / 1000))
#define VZ_DOWN_Q16 \
	((s32)(((s32)C_K3_HOLD_VZ_DOWN_MM_S * 65536 + 500) / 1000))
#define Q16_1M       65536

/* 0.1 m 高度误差按当前高度 P 得到的目标垂速。 */
#define SMALL_TARGET_VZ_Q16 \
	((s32)(((long long)6554 * C_K3_HOLD_H_P_Q16) / 65536))
/* 0.1 m/s 垂速误差持续 200 拍（1 s）按当前 I 得到的积分增量。 */
#define I_1S_Q16 \
	((s32)(((long long)6554 * C_K3_HOLD_VZ_I_NUM * 200) \
		   / C_K3_HOLD_VZ_I_DIV))

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

/* 读取 K6 帧第 idx 个逗号分隔字段。 */
static int k6_field(const char *frame, int idx)
{
	char buf[200];
	char *tok[24];
	int n = 0;

	strncpy(buf, frame, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (char *p = strtok(buf, ","); p && n < 24; p = strtok(NULL, ",")) {
		tok[n++] = p;
	}
	if (n <= idx) return 0x7FFFFFFF;
	return atoi(tok[idx]);
}

int main(void)
{
	K3Hold a;
	s32 out;
	s32 tgt_vz;
	u16 pwm[4] = {258, 258, 258, 258};

	/* 切入：手动 150、高度 1000，首拍输出等于手动，目标垂速为 0。 */
	K3Hold_Init(&a);
	out = K3Hold_Update(&a, 1, 1, 1, 1, 1, 1000, 0, 150);
	if (a.mode != K3_HOLD_ACTIVE || out != 150 || a.trim != 0)
		return fail("entry first frame");
	if (a.target_h_q16 != 1000) return fail("entry target");
	if (K3Hold_GetTargetVzUpQ16(&a) != 0) return fail("entry target vz");

	/* 低于目标 1 m：上升目标垂速饱和到 +100 mm/s。 */
	(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, -Q16_1M, 0, 150);
	tgt_vz = K3Hold_GetTargetVzUpQ16(&a);
	printf("below 1m target_vz=%d\n", tgt_vz);
	if (tgt_vz != VZ_UP_Q16) return fail("up target vz limit");
	if (!(K3Hold_GetLimitFlags(&a) & 0x01u)) return fail("up limit flag");
	// K6 遥测把 NED 目标垂速转成向上为正：上升目标应显示 +100 mm/s。
	g_have_frame = 0;
	K3Hold_Service(&a, 10000000u, pwm);
	if (!g_have_frame
		|| k6_field(g_frame, 8) != C_K3_HOLD_VZ_UP_MM_S)
		return fail("K6 up target vz sign");

	/* 高于目标 1 m：下降目标垂速饱和到 -50 mm/s。 */
	(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, Q16_1M, 0, 150);
	tgt_vz = K3Hold_GetTargetVzUpQ16(&a);
	printf("above 1m target_vz=%d\n", tgt_vz);
	if (tgt_vz != -VZ_DOWN_Q16) return fail("down target vz limit");
	if (!(K3Hold_GetLimitFlags(&a) & 0x02u)) return fail("down limit flag");
	// 下降目标在向上为正的遥测里应为 -50 mm/s。
	g_have_frame = 0;
	K3Hold_Service(&a, 15000000u, pwm);
	if (!g_have_frame
		|| k6_field(g_frame, 8) != -C_K3_HOLD_VZ_DOWN_MM_S)
		return fail("K6 down target vz sign");

	/* 低于目标 0.1 m：线性区约为 +0.015 m/s。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 150);
	(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, -6554, 0, 150);
	tgt_vz = K3Hold_GetTargetVzUpQ16(&a);
	printf("below 0.1m target_vz=%d want=%d\n", tgt_vz,
		   SMALL_TARGET_VZ_Q16);
	if (tgt_vz < SMALL_TARGET_VZ_Q16 - 3
		|| tgt_vz > SMALL_TARGET_VZ_Q16 + 3)
		return fail("small error proportional");

	/* 静止且低于目标：应加推力。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (int i = 0; i < 40; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, -6554, 0, 0);
	printf("below static trim=%d out=%d\n", a.trim, out);
	if (a.trim <= 0 || out <= 0)
		return fail("below target static adds thrust");

	/* 静止且高于目标：应减推力。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (int i = 0; i < 40; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 6554, 0, 0);
	printf("above static trim=%d out=%d\n", a.trim, out);
	if (a.trim >= 0 || out >= 0)
		return fail("above target static reduces thrust");

	/* 实际下降 0.2 m/s，目标为 0：应加推力刹车。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (int i = 0; i < 30; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, -13107, 0);
	printf("descending fast trim=%d out=%d\n", a.trim, out);
	if (a.trim <= 0 || out <= 0) return fail("descending fast adds thrust");

	/* 实际上升 0.3 m/s，目标为 0：应减推力。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (int i = 0; i < 30; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 19660, 0);
	printf("ascending fast trim=%d out=%d\n", a.trim, out);
	if (a.trim >= 0 || out >= 0) return fail("ascending fast reduces thrust");

	/* 持续 1 cm 小偏差：Q8 余数和输出增量应产生正的平均修正，
	 * 不能被整数取整完全吞掉。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	{
		s32 corr_sum = 0;
		for (int i = 0; i < 100; i++) {
			out = K3Hold_Update(&a, 0, 1, 1, 1, 1, -655, 0, 0);
			corr_sum += out;
		}
		printf("small error trim=%d out=%d sum=%d\n", a.trim, out, corr_sum);
		if (corr_sum <= 0) return fail("small correction swallowed");
	}

#if C_K3_HOLD_VZ_I_NUM != 0
	/* 目标垂速为零，实际下降 0.1 m/s 持续 1 s：NED 积分应约为
	 * -0.01 m/s²（-655 Q16），输出加推力；实际上升方向相反。
	 * 期望值按 FlightTuning.h 的 I 参数计算，便于用户自行调参。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (int i = 0; i < 200; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, -6554, 0);
	{
		s32 iv = K3Hold_GetVzIntegralQ16(&a);
		printf("descent 1s I=%d want=%d trim=%d\n", iv,
			   -I_1S_Q16, a.trim);
		if (iv > -I_1S_Q16 + 3 || iv < -I_1S_Q16 - 3)
			return fail("descent integral sign/magnitude");
		if (a.trim <= 0) return fail("descent integral must add thrust");
	}
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (int i = 0; i < 200; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 6554, 0);
	{
		s32 iv = K3Hold_GetVzIntegralQ16(&a);
		printf("ascent 1s I=%d want=%d trim=%d\n", iv,
			   I_1S_Q16, a.trim);
		if (iv < I_1S_Q16 - 3 || iv > I_1S_Q16 + 3)
			return fail("ascent integral sign/magnitude");
		if (a.trim >= 0) return fail("ascent integral must reduce thrust");
	}

	/* 基础 PWM 已到 60（手动 -307）但修正量未到限幅：
	 * 继续要求减推力时积分冻结；反向要求加推力时允许重新累积。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, -307);
	for (int i = 0; i < 200; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 6554, -307);
	{
		s32 iv = K3Hold_GetVzIntegralQ16(&a);
		printf("pwm60 freeze I=%d trim=%d\n", iv, a.trim);
		if (iv < -1 || iv > 1) return fail("pwm min freeze");
		if (a.trim <= -C_K3_HOLD_TRIM_LIMIT)
			return fail("pwm min trim reached limit too early");
	}
	for (int i = 0; i < 200; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, -6554, -307);
	{
		s32 iv = K3Hold_GetVzIntegralQ16(&a);
		printf("pwm60 reverse I=%d trim=%d\n", iv, a.trim);
		if (iv > -I_1S_Q16 + 3 || iv < -I_1S_Q16 - 3)
			return fail("pwm min reverse did not accumulate");
	}

	/* 基础 PWM 已到 330（手动 307）：继续要求加推力时冻结，
	 * 反向要求减推力时允许累积。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 307);
	for (int i = 0; i < 200; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, -6554, 307);
	{
		s32 iv = K3Hold_GetVzIntegralQ16(&a);
		printf("pwm330 freeze I=%d trim=%d\n", iv, a.trim);
		if (iv < -1 || iv > 1) return fail("pwm max freeze");
	}
	for (int i = 0; i < 200; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 6554, 307);
	{
		s32 iv = K3Hold_GetVzIntegralQ16(&a);
		printf("pwm330 reverse I=%d trim=%d\n", iv, a.trim);
		if (iv < I_1S_Q16 - 3 || iv > I_1S_Q16 + 3)
			return fail("pwm max reverse did not accumulate");
	}
#else
	printf("I=0, skip integral magnitude/anti-windup checks\n");
#endif

	/* 大幅下降且垂速向下：修正应到 +40 限幅并置位；
	 * 修正到限幅后积分也冻结，继续要求加推力时不再增长。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (int i = 0; i < 200; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, -5 * Q16_1M, -Q16_1M, 0);
	{
		s32 iv1 = K3Hold_GetVzIntegralQ16(&a);
		for (int i = 0; i < 100; i++)
			out = K3Hold_Update(&a, 0, 1, 1, 1, 1,
								-5 * Q16_1M, -Q16_1M, 0);
		s32 iv2 = K3Hold_GetVzIntegralQ16(&a);
		printf("trim limit=%d flags=%u I=%d/%d\n", a.trim,
			   K3Hold_GetLimitFlags(&a), iv1, iv2);
		if (a.trim != C_K3_HOLD_TRIM_LIMIT) return fail("trim limit");
		if (!(K3Hold_GetLimitFlags(&a) & 0x04u)) return fail("trim limit flag");
		if (iv1 != iv2) return fail("trim limit integral not frozen");
#if C_K3_HOLD_VZ_I_NUM != 0
		if (!(K3Hold_GetLimitFlags(&a) & 0x20u))
			return fail("integral frozen flag");
#endif
	}

	/* 第二次按键：停止修正并平滑交回手动。 */
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, -5 * Q16_1M, 0, 0);
	if (a.mode != K3_HOLD_RETURN
		|| a.exit_reason != K3_HOLD_EXIT_SECOND_KEY || a.trim != 0)
		return fail("second key return");
	if (K3Hold_GetVzIntegralQ16(&a) != 0)
		return fail("integral not cleared on second key");
	for (int i = 0; i < 100 && a.mode == K3_HOLD_RETURN; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, 0);
	if (a.mode != K3_HOLD_OFF || out != 0) return fail("return to manual");
	// 重新切入时积分必须从 0 开始。
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	if (a.mode != K3_HOLD_ACTIVE || K3Hold_GetVzIntegralQ16(&a) != 0)
		return fail("integral not cleared on re-entry");

	/* 气压失效：停止修正并交回，积分清零。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (int i = 0; i < 50; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, -6554, 0);
#if C_K3_HOLD_VZ_I_NUM != 0
	if (K3Hold_GetVzIntegralQ16(&a) == 0)
		return fail("baro setup integral");
#endif
	out = K3Hold_Update(&a, 0, 1, 1, 1, 0, 0, 0, 0);
	if (a.mode != K3_HOLD_RETURN
		|| a.exit_reason != K3_HOLD_EXIT_BARO_INVALID || a.trim != 0)
		return fail("baro invalid return");
	if (K3Hold_GetVzIntegralQ16(&a) != 0)
		return fail("baro invalid did not clear integral");
	(void)out;

	/* 上锁：直接退出，积分清零。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (int i = 0; i < 50; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, -6554, 0);
#if C_K3_HOLD_VZ_I_NUM != 0
	if (K3Hold_GetVzIntegralQ16(&a) == 0)
		return fail("disarm setup integral");
#endif
	out = K3Hold_Update(&a, 0, 0, 1, 1, 1, 0, 0, 0);
	if (a.mode != K3_HOLD_OFF || a.exit_reason != K3_HOLD_EXIT_DISARMED)
		return fail("disarm exit");
	if (K3Hold_GetVzIntegralQ16(&a) != 0)
		return fail("disarm did not clear integral");

	printf("PASS k3 cascade: limits, proportional, brake, rounding, return\n");
	return 0;
}
