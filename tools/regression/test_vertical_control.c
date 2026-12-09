/*
 * 垂向控制 200 Hz 中位定高 / 杆量控垂速主机回归。
 *
 * 覆盖：切入总油门连续、按当拍 P 初始化积分、中位锁高一次、
 * 离中高度误差不参与、满杆升降目标、回中锁新高度且只锁一次、
 * 模式切换积分/总油门连续、实际 PWM 饱和时积分冻结和反向恢复、
 * K6 字段兼容与 bit6 模式区分。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "VerticalControl.h"
#include "FlightTuning.h"
#include "MotorMixer.h"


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
	return (C_VERTICAL_STICK_VZ_UP_MM_S * 65536 + 500) / 1000;
}

static s32 stick_down_q16(void)
{
	return (C_VERTICAL_STICK_VZ_DOWN_MM_S * 65536 + 500) / 1000;
}

static s32 update_prev(VerticalControl *a, u8 key, s32 h_mm, s32 vz_mm_s,
					   s32 manual, s32 prev_total)
{
	return VerticalControl_Update(a, key, 1, 1, 1, 1,
						 mm_q16(h_mm), mm_q16(vz_mm_s), manual,
						 prev_total);
}

static s32 update_prev_q16(VerticalControl *a, u8 key, s32 h_q16, s32 vz_q16,
						   s32 manual, s32 prev_total)
{
	return VerticalControl_Update(a, key, 1, 1, 1, 1, h_q16, vz_q16,
						   manual, prev_total);
}

static s32 update(VerticalControl *a, u8 key, s32 h_mm, s32 vz_mm_s, s32 manual)
{
	// 常规用例假设上一拍就是当前手动油门，便于核对首拍连续。
	return update_prev(a, key, h_mm, vz_mm_s, manual,
					   MotorMixer_ManualThrustQ16(manual));
}

static int enter_center(VerticalControl *a, s32 h_mm)
{
	s32 out = update(a, 1, h_mm, 0, 0);

	if (a->mode != VERTICAL_ACTIVE || out != 0 || a->base_throttle != 0
		|| a->trim != 0 || a->target_h_q16 != mm_q16(h_mm))
		return fail("center entry state");
	out = update(a, 0, h_mm, 0, 0);
	if (a->mode != VERTICAL_ACTIVE || out != 0 || a->trim != 0
		|| a->target_h_q16 != mm_q16(h_mm)
		|| VerticalControl_GetTargetVzUpQ16(a) != 0
		|| (VerticalControl_GetLimitFlags(a) & 0x40u))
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
	VerticalControl a;
	s32 out;
	u16 pwm[4] = {100, 101, 102, 103};
	s32 deadband = C_VERTICAL_STICK_CENTER_DEADBAND;

	printf("stick up=%d mm/s down=%d mm/s deadband=%d\n",
		   C_VERTICAL_STICK_VZ_UP_MM_S, C_VERTICAL_STICK_VZ_DOWN_MM_S,
		   C_VERTICAL_STICK_CENTER_DEADBAND);
	if (stick_up_q16() != 32768 || stick_down_q16() != 16384
		|| C_VERTICAL_VZ_P != 3)
		return fail("K3 flight settings");

	/* 1. 中位切入：首拍/首个控制拍连续，锁高一次。 */
	VerticalControl_Init(&a);
	if (enter_center(&a, 1000)) return 1;

	/* 2. 满杆上/下目标；高度误差不参与。 */
	out = update(&a, 0, 1000, 0, MOTOR_STICK_MAX);
	if (VerticalControl_GetTargetVzUpQ16(&a) != stick_up_q16()
		|| !(VerticalControl_GetLimitFlags(&a) & 0x40u))
		return fail("full stick up target");
	out = update(&a, 0, 5000, 0, 100);
	s32 off_target = VerticalControl_GetTargetVzUpQ16(&a);
	(void)out;
	out = update(&a, 0, -5000, 0, 100);
	if (VerticalControl_GetTargetVzUpQ16(&a) != off_target)
		return fail("off-center height error used");

	out = update(&a, 0, 0, 0, -MOTOR_STICK_MAX);
	if (VerticalControl_GetTargetVzUpQ16(&a) != -stick_down_q16()
		|| !(VerticalControl_GetLimitFlags(&a) & 0x40u))
		return fail("full stick down target");

	/* 中位 10 m 高度误差应得到约 ±1.50 m/s，越过两个满杆限值。 */
	VerticalControl_Init(&a);
	if (enter_center(&a, 0)) return 1;
	(void)update(&a, 0, -10000, 0, 0);
	printf("center large up target=%d mm/s flags=0x%02X\n",
		   VerticalControl_GetTargetVzUpQ16(&a) * 1000 / 65536,
		   VerticalControl_GetLimitFlags(&a));
	if (VerticalControl_GetTargetVzUpQ16(&a) != 10 * C_VERTICAL_HEIGHT_P_Q16
		|| (VerticalControl_GetLimitFlags(&a) & 0x03u))
		return fail("center up limit still active");
	(void)update(&a, 0, 10000, 0, 0);
	printf("center large down target=%d mm/s flags=0x%02X\n",
		   VerticalControl_GetTargetVzUpQ16(&a) * 1000 / 65536,
		   VerticalControl_GetLimitFlags(&a));
	if (VerticalControl_GetTargetVzUpQ16(&a) != -10 * C_VERTICAL_HEIGHT_P_Q16
		|| (VerticalControl_GetLimitFlags(&a) & 0x03u))
		return fail("center down limit still active");

	/* 3. 死区边缘连续到零。 */
	out = update(&a, 0, 0, 0, 0);
	if (VerticalControl_GetTargetVzUpQ16(&a) != 0)
		return fail("center target at deadband");
	out = update(&a, 0, 0, 0, deadband);
	if (VerticalControl_GetLimitFlags(&a) & 0x40u)
		return fail("deadband edge should be center");
	out = update(&a, 0, 0, 0, deadband + 1);
	if (VerticalControl_GetTargetVzUpQ16(&a) <= 0
		|| !(VerticalControl_GetLimitFlags(&a) & 0x40u))
		return fail("deadband+1 should be small up");

	/* 4. 回中只锁一次新高度。 */
	VerticalControl_Init(&a);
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
	VerticalControl_Init(&a);
	out = update(&a, 1, 0, 0, 150);
	if (out != 150 || a.trim != 0 || a.mode != VERTICAL_ACTIVE)
		return fail("off-center entry frame");
	out = update(&a, 0, 0, 0, 150);
	if (out != 150 || a.trim != 0)
		return fail("off-center first active jump");
	s32 i_before = VerticalControl_GetVzIntegralQ16(&a);
	s32 trim_before = a.trim;
	s32 base_before = a.base_throttle;

	/* 6. 离中 -> 中位：积分不重置，总油门按每拍 1 单位连续。 */
	out = update(&a, 0, 0, 0, 0);
	s32 i_after = VerticalControl_GetVzIntegralQ16(&a);
	if (a.base_throttle != base_before)
		return fail("mode switch changed base");
	if (i_after == 0 && i_before != 0)
		return fail("mode switch reset integral");
	if (abs(a.trim - trim_before) > C_VERTICAL_TRIM_STEP)
		return fail("mode switch throttle step");
	(void)out;

	/* 7. 上边界饱和：满杆总推力对应共同 PWM 400，积分冻结，反向恢复。 */
	VerticalControl_Init(&a);
	(void)update(&a, 1, 0, -5000, MOTOR_STICK_MAX);
	for (int i = 0; i < 10; i++)
		(void)update(&a, 0, 0, -5000, MOTOR_STICK_MAX);
	if (MotorMixer_CommonPwmFromTotalQ16(
			MotorMixer_ManualThrustQ16(a.base_throttle + a.trim)) != 400
		|| !(VerticalControl_GetLimitFlags(&a) & 0x20u))
		return fail("upper saturation freeze");
	s32 i_frozen = VerticalControl_GetVzIntegralQ16(&a);
	(void)update(&a, 0, 0, 5000, MOTOR_STICK_MAX);
	if (VerticalControl_GetLimitFlags(&a) & 0x20u)
		return fail("upper saturation did not clear on reverse");
	if (VerticalControl_GetVzIntegralQ16(&a) == i_frozen)
		return fail("upper reverse integral did not move");

	/* 8. 下边界饱和：最低杆总推力 0，实际共同 PWM 0，积分冻结，反向恢复。 */
	VerticalControl_Init(&a);
	(void)update(&a, 1, 0, 5000, -MOTOR_STICK_MAX);
	for (int i = 0; i < 10; i++)
		(void)update(&a, 0, 0, 5000, -MOTOR_STICK_MAX);
	if (MotorMixer_CommonPwmFromTotalQ16(
			MotorMixer_ManualThrustQ16(a.base_throttle + a.trim)) != 0
		|| !(VerticalControl_GetLimitFlags(&a) & 0x20u))
		return fail("lower saturation freeze");
	i_frozen = VerticalControl_GetVzIntegralQ16(&a);
	(void)update(&a, 0, 0, -5000, -MOTOR_STICK_MAX);
	if (VerticalControl_GetLimitFlags(&a) & 0x20u)
		return fail("lower saturation did not clear on reverse");
	if (VerticalControl_GetVzIntegralQ16(&a) == i_frozen)
		return fail("lower reverse integral did not move");

	/* 9. K6：bit6 区分控垂速，target_vz/PWM 可见，offset 固定 0。 */
	VerticalControl_Init(&a);
	if (enter_center(&a, 1000)) return 1;
	(void)update(&a, 0, 1000, 0, 100);       // 离中控垂速
	VerticalControl_Service(&a, 5000000u, pwm);
	if (g_len == 0 || strncmp(g_frame, "K6,", 3) != 0)
		return fail("K6 frame missing");
	if ((k6_field(15) & 0x40) == 0)
		return fail("K6 bit6 not set in vz mode");
	{
		int expected = (int)(((long long)(100 - deadband)
							  * C_VERTICAL_STICK_VZ_UP_MM_S)
							 / (MOTOR_STICK_MAX - deadband));
		if (abs(k6_field(8) - expected) > 2)
			return fail("K6 target vz");
	}
	if (k6_field(17) != 0)
		return fail("K6 offset not zero");
	if (k6_field(16) != MotorMixer_CommonPwmFromTotalQ16(
			MotorMixer_ManualThrustQ16(a.base_throttle)))
		return fail("K6 hover/base pwm");
	if (k6_field(18) != pwm[0] || k6_field(21) != pwm[3])
		return fail("K6 PWM passthrough");

	/* 10. 同包改杆切入：首拍继承上一拍总推力，当前杆只给目标垂速。 */
	VerticalControl_Init(&a);
	out = update_prev(&a, 1, 0, 0, 0, MotorMixer_ManualThrustQ16(150));
	if (a.mode != VERTICAL_ACTIVE || a.base_throttle < 149
		|| a.base_throttle > 151 || out < 149 || out > 151)
		return fail("same-packet entry did not inherit thrust");
	if (VerticalControl_GetTargetVzUpQ16(&a) != 0
		|| (VerticalControl_GetLimitFlags(&a) & 0x40u))
		return fail("same-packet entry target vz");
	if (VerticalControl_TakeEvent(&a) != VERTICAL_EVENT_ENTRY)
		return fail("entry event");

	/* 11. K3 修正/积分使用正式推力映射：中位基础 PWM 为 176。 */
	VerticalControl_Init(&a);
	if (enter_center(&a, 1000)) return 1;
	(void)update(&a, 0, 1000, 0, 100);
	VerticalControl_Service(&a, 6000000u, pwm);
	if (k6_field(16) != 176)
		return fail("K6 base pwm not total-thrust mapping");

	/* 12. 事件码：按键退出、气压失效退出、上锁退出。 */
	(void)update(&a, 1, 1000, 0, 100);
	if (VerticalControl_TakeEvent(&a) != VERTICAL_EVENT_KEY_EXIT)
		return fail("key exit event");
	VerticalControl_Init(&a);
	(void)update(&a, 1, 1000, 0, 0);
	if (VerticalControl_TakeEvent(&a) != VERTICAL_EVENT_ENTRY)
		return fail("re-enter event");
	{
		// 气压失效由调用方用 baro_ok=0 表达，直接调用以保留其它标志。
		(void)VerticalControl_Update(&a, 0, 1, 1, 1, 0,
									 mm_q16(1000), 0, 0, 0);
	}
	if (VerticalControl_TakeEvent(&a) != VERTICAL_EVENT_BARO_EXIT)
		return fail("baro exit event");
	VerticalControl_Init(&a);
	(void)update(&a, 1, 1000, 0, 0);
	(void)VerticalControl_Update(&a, 0, 0, 1, 1, 1,
								 mm_q16(1000), 0, 0, 0);
	if (VerticalControl_TakeEvent(&a) != VERTICAL_EVENT_DISARM_EXIT)
		return fail("disarm exit event");

	/* 13. 低推力、零垂速误差长期保持：修正、积分和输出都不漂移。 */
	VerticalControl_Init(&a);
	out = update(&a, 1, 0, -250, -MOTOR_STICK_MAX);
	if (a.mode != VERTICAL_ACTIVE || out != -MOTOR_STICK_MAX
		|| a.trim != 0)
		return fail("low-thrust entry");
	for (int i = 0; i < 400; i++) {
		out = update(&a, 0, 0, -250, -MOTOR_STICK_MAX);
		if (out != -MOTOR_STICK_MAX || a.trim != 0
			|| VerticalControl_GetVzIntegralQ16(&a) != 0
			|| MotorMixer_CommonPwmFromTotalQ16(
				MotorMixer_ManualThrustQ16(out)) != 0)
			return fail("low-thrust zero-error drift");
	}

	/* 14. 小正推力零误差：−306/−300 起点的 PWM→推力往返量化不得
	 * 把基础推力抬高成非零 trim，否则会持续漂移。 */
	for (int thr = -306; thr <= -300; thr += 6) {
		s32 down_q16 = ((s32)C_VERTICAL_STICK_VZ_DOWN_MM_S * 65536 + 500)
					   / 1000;
		s32 span = MOTOR_STICK_MAX - deadband;
		s32 target = ((-thr - deadband) * down_q16) / span;

		VerticalControl_Init(&a);
		out = update_prev_q16(&a, 1, 0, -target, thr,
							  MotorMixer_ManualThrustQ16(thr));
		if (a.mode != VERTICAL_ACTIVE || out != thr || a.trim != 0)
			return fail("small positive thrust entry");
		for (int i = 0; i < 400; i++) {
			out = update_prev_q16(&a, 0, 0, -target, thr,
								  MotorMixer_ManualThrustQ16(thr));
			if (out != thr || a.trim != 0
				|| VerticalControl_GetVzIntegralQ16(&a) != 0)
				return fail("small positive thrust drift");
		}
	}

	printf("PASS K3 low thrust: zero-error hold trim/integral/pwm stable\n");
	printf("PASS K3 small thrust: -306/-300 zero-error round-trip stable\n");
	printf("center hold, stick %d/%d, return lock, PI continuity, "
		   "saturation freeze/reverse, K6 mode PASS\n",
		   C_VERTICAL_STICK_VZ_UP_MM_S, C_VERTICAL_STICK_VZ_DOWN_MM_S);
	printf("PASS K3 entry/thrust mapping: inherit prev T, base pwm=176, "
		   "events=entry/key/baro/disarm\n");
	return 0;
}
