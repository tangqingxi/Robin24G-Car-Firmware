/*
 * K3 200 Hz 中位定高 / 杆量控垂速控制律主机回归。
 *
 * 覆盖：切入总油门连续、按当拍 P 初始化积分、中位锁高一次、
 * 离中高度误差不参与、满杆升降目标、回中锁新高度且只锁一次、
 * 模式切换积分/总油门连续、实际 PWM 饱和时积分冻结和反向恢复、
 * K6 的新旧格式兼容与 bit6 模式区分。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "K3Hold.h"
#include "FlightTuning.h"
#include "MotorMixer.h"

#if !C_BARO64_K3_200
#error "本回归必须用 -DC_BARO64_K3_200=1 构建"
#endif

volatile unsigned char uart_send_end = 1;
static char g_frame[256];
static int g_len;

u8 UartTrySend(unsigned char *d, unsigned char n)
{
	if (n < sizeof(g_frame)) {
		memcpy(g_frame, d, n);
		g_frame[n] = 0;
		g_len = n;
	}
	return 1;
}

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static s32 mm_q16(s32 mm)
{
	return (mm * 65536 + (mm >= 0 ? 500 : -500)) / 1000;
}

static s32 stick_up_q16(void)
{
	return (C_K3_HOLD_STICK_VZ_UP_MM_S * 65536 + 500) / 1000;
}

static s32 stick_down_q16(void)
{
	return (C_K3_HOLD_STICK_VZ_DOWN_MM_S * 65536 + 500) / 1000;
}

/* 历史锁存 K3 的 100/50 mm/s 目标只作为“当前已不再限幅”的对照值。 */
#define K3_OLD_CENTER_VZ_UP_MM_S    100
#define K3_OLD_CENTER_VZ_DOWN_MM_S  50

static s32 center_up_q16(void)
{
	return (K3_OLD_CENTER_VZ_UP_MM_S * 65536 + 500) / 1000;
}

static s32 center_down_q16(void)
{
	return (K3_OLD_CENTER_VZ_DOWN_MM_S * 65536 + 500) / 1000;
}

static s32 update(K3Hold *a, u8 key, s32 h_mm, s32 vz_mm_s, s32 manual)
{
	return K3Hold_Update(a, key, 1, 1, 1, 1,
						 mm_q16(h_mm), mm_q16(vz_mm_s), manual);
}

static int enter_center(K3Hold *a, s32 h_mm)
{
	s32 out = update(a, 1, h_mm, 0, 0);

	if (a->mode != K3_HOLD_ACTIVE || out != 0 || a->base_throttle != 0
		|| a->trim != 0 || a->target_h_q16 != mm_q16(h_mm))
		return fail("center entry state");
	out = update(a, 0, h_mm, 0, 0);
	if (a->mode != K3_HOLD_ACTIVE || out != 0 || a->trim != 0
		|| a->target_h_q16 != mm_q16(h_mm)
		|| K3Hold_GetTargetVzUpQ16(a) != 0
		|| (K3Hold_GetLimitFlags(a) & 0x40u))
		return fail("center first active");
	return 0;
}

/* K6 第 idx 个逗号字段。 */
static int k6_field(int idx)
{
	char buf[256];
	char *tok[32];
	int n = 0;
	char *p;

	strncpy(buf, g_frame, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (p = strtok(buf, ","); p && n < 32; p = strtok(NULL, ",")) {
		tok[n++] = p;
	}
	if (n <= idx) return 0x7FFFFFFF;
	return atoi(tok[idx]);
}

int main(void)
{
	K3Hold a;
	s32 out;
	u16 pwm[4] = {100, 101, 102, 103};
	s32 deadband = C_K3_HOLD_STICK_CENTER_DEADBAND;

	printf("stick up=%d mm/s down=%d mm/s deadband=%d\n",
		   C_K3_HOLD_STICK_VZ_UP_MM_S, C_K3_HOLD_STICK_VZ_DOWN_MM_S,
		   C_K3_HOLD_STICK_CENTER_DEADBAND);

	/* 1. 中位切入：首拍/首个控制拍连续，锁高一次。 */
	K3Hold_Init(&a);
	if (enter_center(&a, 1000)) return 1;

	/* 2. 满杆上/下目标；高度误差不参与。 */
	out = update(&a, 0, 1000, 0, MOTOR_STICK_MAX);
	if (K3Hold_GetTargetVzUpQ16(&a) != stick_up_q16()
		|| !(K3Hold_GetLimitFlags(&a) & 0x40u))
		return fail("full stick up target");
	out = update(&a, 0, 5000, 0, 100);
	s32 off_target = K3Hold_GetTargetVzUpQ16(&a);
	(void)out;
	out = update(&a, 0, -5000, 0, 100);
	if (K3Hold_GetTargetVzUpQ16(&a) != off_target)
		return fail("off-center height error used");

	out = update(&a, 0, 0, 0, -MOTOR_STICK_MAX);
	if (K3Hold_GetTargetVzUpQ16(&a) != -stick_down_q16()
		|| !(K3Hold_GetLimitFlags(&a) & 0x40u))
		return fail("full stick down target");

	/* 新版中位取消 100/50 mm/s 目标垂速限幅：给 10 m 高度误差，
	 * 目标垂速应分别越过旧的 -0.10 m/s（上升）和 +0.05 m/s（下降），
	 * 且 bit0/bit1 不置位。 */
	K3Hold_Init(&a);
	if (enter_center(&a, 0)) return 1;
	(void)update(&a, 0, -10000, 0, 0);
	printf("center large up target=%d mm/s old_limit=%d flags=0x%02X\n",
		   K3Hold_GetTargetVzUpQ16(&a) * 1000 / 65536,
		   K3_OLD_CENTER_VZ_UP_MM_S, K3Hold_GetLimitFlags(&a));
	if (K3Hold_GetTargetVzUpQ16(&a) <= center_up_q16()
		|| (K3Hold_GetLimitFlags(&a) & 0x03u))
		return fail("center up limit still active");
	(void)update(&a, 0, 10000, 0, 0);
	printf("center large down target=%d mm/s old_limit=%d flags=0x%02X\n",
		   K3Hold_GetTargetVzUpQ16(&a) * 1000 / 65536,
		   K3_OLD_CENTER_VZ_DOWN_MM_S, K3Hold_GetLimitFlags(&a));
	if (K3Hold_GetTargetVzUpQ16(&a) >= -center_down_q16()
		|| (K3Hold_GetLimitFlags(&a) & 0x03u))
		return fail("center down limit still active");

	/* 3. 死区边缘连续到零。 */
	out = update(&a, 0, 0, 0, 0);
	if (K3Hold_GetTargetVzUpQ16(&a) != 0)
		return fail("center target at deadband");
	out = update(&a, 0, 0, 0, deadband);
	if (K3Hold_GetLimitFlags(&a) & 0x40u)
		return fail("deadband edge should be center");
	out = update(&a, 0, 0, 0, deadband + 1);
	if (K3Hold_GetTargetVzUpQ16(&a) <= 0
		|| !(K3Hold_GetLimitFlags(&a) & 0x40u))
		return fail("deadband+1 should be small up");

	/* 4. 回中只锁一次新高度。 */
	K3Hold_Init(&a);
	if (enter_center(&a, 1000)) return 1;
	(void)update(&a, 0, 2000, 0, 200);       // 离中
	(void)update(&a, 0, 2000, 0, 0);         // 回中锁 2000
	if (a.target_h_q16 != mm_q16(2000))
		return fail("return center did not lock new height");
	for (int i = 0; i < 20; i++)
		(void)update(&a, 0, 3000, 0, 0);     // 保持中位，不应重复锁
	if (a.target_h_q16 != mm_q16(2000))
		return fail("center height re-locked");

	/* 5. 离中进入：按当拍 P 反推积分，首拍总油门连续。 */
	K3Hold_Init(&a);
	out = update(&a, 1, 0, 0, 150);
	if (out != 150 || a.trim != 0 || a.mode != K3_HOLD_ACTIVE)
		return fail("off-center entry frame");
	out = update(&a, 0, 0, 0, 150);
	if (out != 150 || a.trim != 0)
		return fail("off-center first active jump");
	s32 i_before = K3Hold_GetVzIntegralQ16(&a);
	s32 trim_before = a.trim;
	s32 base_before = a.base_throttle;

	/* 6. 离中 -> 中位：积分不重置，总油门按每拍 1 单位连续。 */
	out = update(&a, 0, 0, 0, 0);
	s32 i_after = K3Hold_GetVzIntegralQ16(&a);
	if (a.base_throttle != base_before)
		return fail("mode switch changed base");
	if (i_after == 0 && i_before != 0)
		return fail("mode switch reset integral");
	if (abs(a.trim - trim_before) > C_K3_HOLD_TRIM_STEP)
		return fail("mode switch throttle step");
	(void)out;

	/* 7. 上边界饱和：切入总油门已在 330，积分冻结，反向恢复。 */
	K3Hold_Init(&a);
	(void)update(&a, 1, 0, -5000, MOTOR_STICK_MAX);
	for (int i = 0; i < 10; i++)
		(void)update(&a, 0, 0, -5000, MOTOR_STICK_MAX);
	if (MotorMixer_Thrust(a.base_throttle + a.trim) != 330
		|| !(K3Hold_GetLimitFlags(&a) & 0x20u))
		return fail("upper saturation freeze");
	s32 i_frozen = K3Hold_GetVzIntegralQ16(&a);
	(void)update(&a, 0, 0, 5000, MOTOR_STICK_MAX);
	if (K3Hold_GetLimitFlags(&a) & 0x20u)
		return fail("upper saturation did not clear on reverse");
	if (K3Hold_GetVzIntegralQ16(&a) == i_frozen)
		return fail("upper reverse integral did not move");

	/* 8. 下边界饱和：切入总油门已在 60，积分冻结，反向恢复。 */
	K3Hold_Init(&a);
	(void)update(&a, 1, 0, 5000, -MOTOR_STICK_MAX);
	for (int i = 0; i < 10; i++)
		(void)update(&a, 0, 0, 5000, -MOTOR_STICK_MAX);
	if (MotorMixer_Thrust(a.base_throttle + a.trim) != 60
		|| !(K3Hold_GetLimitFlags(&a) & 0x20u))
		return fail("lower saturation freeze");
	i_frozen = K3Hold_GetVzIntegralQ16(&a);
	(void)update(&a, 0, 0, -5000, -MOTOR_STICK_MAX);
	if (K3Hold_GetLimitFlags(&a) & 0x20u)
		return fail("lower saturation did not clear on reverse");
	if (K3Hold_GetVzIntegralQ16(&a) == i_frozen)
		return fail("lower reverse integral did not move");

	/* 9. K6：bit6 区分控垂速，target_vz/PWM 可见，offset 固定 0。 */
	K3Hold_Init(&a);
	if (enter_center(&a, 1000)) return 1;
	(void)update(&a, 0, 1000, 0, 100);       // 离中控垂速
	K3Hold_Service(&a, 5000000u, pwm);
	if (g_len == 0 || strncmp(g_frame, "K6,", 3) != 0)
		return fail("K6 frame missing");
	if ((k6_field(15) & 0x40) == 0)
		return fail("K6 bit6 not set in vz mode");
	{
		int expected = (int)(((long long)(100 - deadband)
							  * C_K3_HOLD_STICK_VZ_UP_MM_S)
							 / (MOTOR_STICK_MAX - deadband));
		if (abs(k6_field(8) - expected) > 2)
			return fail("K6 target vz");
	}
	if (k6_field(17) != 0)
		return fail("K6 offset not zero");
	if (k6_field(16) != MotorMixer_Thrust(a.base_throttle))
		return fail("K6 hover/base pwm");
	if (k6_field(18) != pwm[0] || k6_field(21) != pwm[3])
		return fail("K6 PWM passthrough");

	printf("center hold, stick %d/%d, return lock, PI continuity, "
		   "saturation freeze/reverse, K6 mode PASS\n",
		   C_K3_HOLD_STICK_VZ_UP_MM_S, C_K3_HOLD_STICK_VZ_DOWN_MM_S);
	return 0;
}
