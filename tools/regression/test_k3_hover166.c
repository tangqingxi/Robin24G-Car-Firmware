/*
 * K3 悬停 166 串级候选控制回归（主机侧）。
 *
 * 覆盖：手动 PWM 低于/等于/高于基准时切入首拍无跳变；中位 190 PWM
 * 切入后 0/0.25/0.5 秒基础 PWM 为 190/183/176（基准 176）；零高度和垂速误差下
 * 过渡结束到基准；上下修正方向；过渡偏置期间的积分冻结与反向退回；
 * 过渡中退出/气压失效/上锁；重新切入清零；悬停修正可超过原 ±40；
 * 输出边界积分冻结与反向恢复；K6 区分固定基准、基础、请求和实际 PWM。
 * 所有代码注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "K3Hold.h"
#include "FlightTuning.h"
#include "MotorMixer.h"

#if !C_BARO64_K3_CASCADE_HOVER166
#error "本回归必须用 -DC_BARO64_K3_CASCADE_HOVER166=1 构建"
#endif

#define TEST_RAMP_TICKS \
	(((u32)C_K3_HOLD_ENTRY_RAMP_MS * FLIGHT_LOOP_HZ) / 1000u)

volatile unsigned char uart_send_end = 1;
static char g_frame[256];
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

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

/* 读取 K6 帧第 idx 个逗号分隔字段。 */
static int k6_field(const char *frame, int idx)
{
	char buf[256];
	char *tok[28];
	int n = 0;

	strncpy(buf, frame, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (char *p = strtok(buf, ","); p && n < 28; p = strtok(NULL, ",")) {
		tok[n++] = p;
	}
	if (n <= idx) return 0x7FFFFFFF;
	return atoi(tok[idx]);
}

/* 用现有 MotorMixer 反算悬停杆量，并核对整数舍入。 */
static s32 hover_lever(void)
{
	s32 fb = (C_K3_HOLD_HOVER_PWM - MOTOR_THR_MID)
			 * MOTOR_STICK_MAX / MOTOR_THR_SPAN;

	while (MotorMixer_Thrust(fb) < C_K3_HOLD_HOVER_PWM
		   && fb < MOTOR_STICK_MAX)
		fb++;
	while (MotorMixer_Thrust(fb) > C_K3_HOLD_HOVER_PWM
		   && fb > -MOTOR_STICK_MAX)
		fb--;
	return fb;
}

static int check_entry_and_settle(s32 manual)
{
	K3Hold a;
	s32 out;
	s32 hov = hover_lever();

	K3Hold_Init(&a);
	out = K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, manual);
	if (a.mode != K3_HOLD_ACTIVE || out != manual || a.trim != 0) {
		printf("entry manual=%d out=%d mode=%u trim=%d\n",
			   manual, out, a.mode, a.trim);
		return fail("first frame jump");
	}
	for (u32 i = 0; i < TEST_RAMP_TICKS + 50u; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, manual);
	if (a.trim != 0 || a.base_throttle != hov || out != hov) {
		printf("settle manual=%d base=%d hov=%d trim=%d out=%d\n",
			   manual, a.base_throttle, hov, a.trim, out);
		return fail("hover base not reached");
	}
	if (MotorMixer_Thrust(out) != C_K3_HOLD_HOVER_PWM) {
		printf("hover pwm=%d want=%d\n", MotorMixer_Thrust(out),
			   C_K3_HOLD_HOVER_PWM);
		return fail("hover pwm rounding");
	}
	return 0;
}

/* 190 PWM 切入（杆量 0）：基准 176 时 0/0.25/0.5 秒应约为 190/183/176。 */
static int check_ramp_190(s32 hov)
{
	K3Hold a;
	s32 out;
	s32 half = (s32)(TEST_RAMP_TICKS / 2u);
	s32 num = hov * half;
	s32 expect_half;

	if (num < 0) num -= half;
	else num += half;
	expect_half = num / (s32)TEST_RAMP_TICKS;

	K3Hold_Init(&a);
	out = K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	if (out != 0 || MotorMixer_Thrust(out) != 190)
		return fail("190 entry");
	for (u32 i = 0; i < TEST_RAMP_TICKS / 2u; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, 0);
	printf("190 ramp half (%u ms) base=%d pwm=%d expect=%d\n",
		   (unsigned)(C_K3_HOLD_ENTRY_RAMP_MS / 2u), out,
		   MotorMixer_Thrust(out), MotorMixer_Thrust(expect_half));
	if (a.trim != 0 || out != expect_half)
		return fail("190 ramp half");
	for (u32 i = 0; i < TEST_RAMP_TICKS - TEST_RAMP_TICKS / 2u; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, 0);
	printf("190 ramp full (%u ms) base=%d pwm=%d\n",
		   (unsigned)C_K3_HOLD_ENTRY_RAMP_MS, out,
		   MotorMixer_Thrust(out));
	if (out != hov || MotorMixer_Thrust(out) != C_K3_HOLD_HOVER_PWM)
		return fail("190 ramp full");
	return 0;
}

/* 悬停候选去掉 ±40 限幅：用大高度误差和反向垂速把修正推过原上限。
 * add_thrust=1 验证加推力，0 验证减推力；减推力方向还会到达 PWM 下限。 */
static int check_trim_beyond_40(int add_thrust)
{
	K3Hold a;
	s32 h = add_thrust ? -65536 : 65536;
	s32 vz = add_thrust ? -5 * 65536 : 5 * 65536;
	s32 out = 0;
	u8 flags;

	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (u32 i = 0; i < 600u; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, h, vz, 0);
	flags = K3Hold_GetLimitFlags(&a);
	printf("%s trim=%d out=%d pwm=%d I=%d flags=0x%02X\n",
		   add_thrust ? "add" : "reduce", a.trim, out,
		   MotorMixer_Thrust(a.base_throttle + a.trim),
		   K3Hold_GetVzIntegralQ16(&a), flags);
	if (add_thrust) {
		if (a.trim <= C_K3_HOLD_TRIM_LIMIT)
			return fail("add trim does not exceed +40");
		if (a.trim <= 0 || K3Hold_GetVzIntegralQ16(&a) >= 0)
			return fail("add trim direction");
	} else {
		if (a.trim >= -C_K3_HOLD_TRIM_LIMIT)
			return fail("reduce trim does not exceed -40");
		if (a.trim >= 0 || K3Hold_GetVzIntegralQ16(&a) <= 0)
			return fail("reduce trim direction");
		// 减推力方向应到达 PWM 下限，并置积分冻结标志。
		if (MotorMixer_Thrust(a.base_throttle + a.trim) != 60)
			return fail("reduce trim not at pwm min");
		if (!(flags & 0x20u))
			return fail("reduce trim integral not frozen");
	}
	return 0;
}

int main(void)
{
	K3Hold a;
	s32 out;
	s32 hov = hover_lever();
	u16 pwm[4] = {0, 0, 0, 0};

	K3Hold_Init(&a);
	if (MotorMixer_Thrust(hov) != C_K3_HOLD_HOVER_PWM)
		return fail("hover lever rounding");
	printf("hover lever=%d pwm=%d\n", hov,
		   MotorMixer_Thrust(hov));
	if (check_ramp_190(hov)) return 1;

	/* 手动 PWM 分别低于、等于、高于基准：首拍都无跳变，
	 * 过渡结束后基础 PWM 都到基准。 */
	if (check_entry_and_settle(-100)) return 1; /* 约 145 PWM */
	if (check_entry_and_settle(hov)) return 1;  /* 基准 PWM */
	if (check_entry_and_settle(100)) return 1;  /* 约 235 PWM */

	/* 固定悬停基准下的上下修正方向。整数输出可能偶尔为 0，
	 * 因此同时核对积分符号和 20 拍平均输出相对基准的方向。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (u32 i = 0; i < TEST_RAMP_TICKS + 100u; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, -6554, 0, 0);
	{
		s32 sum = 0;
		for (int i = 0; i < 20; i++) {
			out = K3Hold_Update(&a, 0, 1, 1, 1, 1, -6554, 0, 0);
			sum += out - hov;
		}
		printf("below trim=%d out=%d I=%d sum=%d\n", a.trim, out,
			   K3Hold_GetVzIntegralQ16(&a), sum);
		if (a.trim < 0 || K3Hold_GetVzIntegralQ16(&a) >= 0 || sum <= 0)
			return fail("below target adds thrust");
	}

	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (u32 i = 0; i < TEST_RAMP_TICKS + 100u; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 6554, 0, 0);
	{
		s32 sum = 0;
		for (int i = 0; i < 20; i++) {
			out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 6554, 0, 0);
			sum += out - hov;
		}
		printf("above trim=%d out=%d I=%d sum=%d\n", a.trim, out,
			   K3Hold_GetVzIntegralQ16(&a), sum);
		if (a.trim > 0 || K3Hold_GetVzIntegralQ16(&a) <= 0 || sum >= 0)
			return fail("above target reduces thrust");
	}

	/* 实际下降过快：加推力刹车。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (u32 i = 0; i < TEST_RAMP_TICKS + 100u; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, -13107, 0);
	{
		s32 sum = 0;
		for (int i = 0; i < 20; i++) {
			out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, -13107, 0);
			sum += out - hov;
		}
		printf("descending trim=%d out=%d I=%d sum=%d\n", a.trim, out,
			   K3Hold_GetVzIntegralQ16(&a), sum);
		if (a.trim < 0 || K3Hold_GetVzIntegralQ16(&a) >= 0 || sum <= 0)
			return fail("descending fast adds thrust");
	}

	/* 悬停候选去掉 ±40 杆量限幅：加减推力两个方向都应超过 40。 */
	if (check_trim_beyond_40(1)) return 1;
	if (check_trim_beyond_40(0)) return 1;

	/* 切入手动 PWM 低于基准：过渡期间基础 PWM 仍贴 60，
	 * 要求减推力时积分应冻结；过渡结束后允许累积。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, -307);
	for (int i = 0; i < 3; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 6554, -307);
	{
		s32 iv = K3Hold_GetVzIntegralQ16(&a);
		u8 flags = K3Hold_GetLimitFlags(&a);
		printf("entry-low freeze I=%d base=%d flags=0x%02X\n",
			   iv, a.base_throttle, flags);
		if (iv < -1 || iv > 1) return fail("entry-low integral freeze");
		if (!(flags & 0x20u)) return fail("entry-low no freeze flag");
	}
	s32 iv_settled = 0;
	for (int i = 0; i < 300; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 6554, -307);
	{
		s32 iv = K3Hold_GetVzIntegralQ16(&a);
		u8 flags = K3Hold_GetLimitFlags(&a);
		printf("entry-low settled I=%d base=%d flags=0x%02X\n",
			   iv, a.base_throttle, flags);
		if (iv <= 0) return fail("entry-low integral did not resume");
		if (flags & 0x20u) return fail("entry-low freeze did not clear");
		iv_settled = iv;
	}

	/* 反向退回：误差反向后积分应减小，而不是继续冻结或增长。 */
	for (int i = 0; i < 200; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, -6554, -307);
	{
		s32 iv = K3Hold_GetVzIntegralQ16(&a);
		printf("entry-low reverse I=%d before=%d\n", iv, iv_settled);
		if (iv >= iv_settled) return fail("entry-low integral did not unwind");
	}

	/* 过渡途中第二次按 K3：从当时输出平滑交回手动。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (u32 i = 0; i < TEST_RAMP_TICKS / 2u; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, 0);
	out = K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	printf("mid-ramp exit out=%d mode=%u\n", out, a.mode);
	if (a.mode != K3_HOLD_RETURN
		|| a.exit_reason != K3_HOLD_EXIT_SECOND_KEY || a.trim != 0)
		return fail("mid-ramp second key");
	for (u32 i = 0; i < 200u && a.mode == K3_HOLD_RETURN; i++)
		out = K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, 0);
	if (a.mode != K3_HOLD_OFF || out != 0)
		return fail("mid-ramp return to manual");

	/* 过渡途中气压失效：停止修正、交回并清零积分。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (u32 i = 0; i < TEST_RAMP_TICKS / 2u; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, 0);
	out = K3Hold_Update(&a, 0, 1, 1, 1, 0, 0, 0, 0);
	if (a.mode != K3_HOLD_RETURN
		|| a.exit_reason != K3_HOLD_EXIT_BARO_INVALID || a.trim != 0
		|| K3Hold_GetVzIntegralQ16(&a) != 0)
		return fail("mid-ramp baro invalid");
	(void)out;

	/* 过渡途中上锁：直接退出。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 0);
	for (u32 i = 0; i < TEST_RAMP_TICKS / 2u; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, 0);
	out = K3Hold_Update(&a, 0, 0, 1, 1, 1, 0, 0, 0);
	if (a.mode != K3_HOLD_OFF || a.exit_reason != K3_HOLD_EXIT_DISARMED
		|| K3Hold_GetVzIntegralQ16(&a) != 0)
		return fail("mid-ramp disarm");
	(void)out;

	/* 重新切入清零：先累积积分，第二次按键交回，再切入检查归零。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, -307);
	for (int i = 0; i < 50; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, -6554, -307);
	if (K3Hold_GetVzIntegralQ16(&a) == 0)
		return fail("re-entry setup integral");
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, -6554, -307);
	if (K3Hold_GetVzIntegralQ16(&a) != 0)
		return fail("integral not cleared on second key");
	for (int i = 0; i < 200 && a.mode == K3_HOLD_RETURN; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, -307);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, -307);
	if (a.mode != K3_HOLD_ACTIVE || K3Hold_GetVzIntegralQ16(&a) != 0)
		return fail("integral not cleared on re-entry");

	/* K6：首拍记录固定基准、过渡偏置、基础、请求和实际 PWM。 */
	K3Hold_Init(&a);
	(void)K3Hold_Update(&a, 1, 1, 1, 1, 1, 0, 0, 100);
	g_have_frame = 0;
	K3Hold_Service(&a, 10000000u, pwm);
	if (!g_have_frame) return fail("K6 not sent");
	printf("K6 entry base=%d base_pwm=%d hover=%d offset=%d req=%d\n",
		   k6_field(g_frame, 12), k6_field(g_frame, 13),
		   k6_field(g_frame, 16), k6_field(g_frame, 17),
		   k6_field(g_frame, 14));
	if (k6_field(g_frame, 16) != C_K3_HOLD_HOVER_PWM)
		return fail("K6 hover pwm field");
	if (k6_field(g_frame, 17) != 100 - hov)
		return fail("K6 offset field");
	if (k6_field(g_frame, 12) != 100
		|| k6_field(g_frame, 14) != 100)
		return fail("K6 entry base/request");

	/* 1 秒时 K6 基础在过渡中点；2 秒后到悬停杆量、偏置归零。 */
	for (u32 i = 0; i < TEST_RAMP_TICKS / 2u; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, 100);
	g_have_frame = 0;
	K3Hold_Service(&a, 15000000u, pwm);
	{
		s32 half = (s32)(TEST_RAMP_TICKS / 2u);
		s32 num = (hov - 100) * half;
		s32 expect_base;
		if (num < 0) num -= half;
		else num += half;
		expect_base = 100 + num / (s32)TEST_RAMP_TICKS;
		printf("K6 half ramp base=%d offset=%d expect=%d\n",
			   k6_field(g_frame, 12), k6_field(g_frame, 17),
			   expect_base);
		if (!g_have_frame || k6_field(g_frame, 12) != expect_base
			|| k6_field(g_frame, 17) != expect_base - hov)
			return fail("K6 half ramp");
	}
	for (u32 i = TEST_RAMP_TICKS / 2u; i < TEST_RAMP_TICKS; i++)
		(void)K3Hold_Update(&a, 0, 1, 1, 1, 1, 0, 0, 100);
	g_have_frame = 0;
	K3Hold_Service(&a, 20000000u, pwm);
	if (!g_have_frame || k6_field(g_frame, 12) != hov
		|| k6_field(g_frame, 13) != C_K3_HOLD_HOVER_PWM
		|| k6_field(g_frame, 17) != 0)
		return fail("K6 settled base/offset");

	printf("PASS k3 hover166: entry, hover pwm, direction, freeze, K6\n");
	return 0;
}
