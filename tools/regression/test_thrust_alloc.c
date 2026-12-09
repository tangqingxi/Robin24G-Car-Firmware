/*
 * 手动总推力映射与零推力混控回归。
 *
 * 覆盖：最低杆 0、中位 mg、最高杆四路 PWM 上限总推力；
 * 中位无差动四路 176、最高四路 400、零推力带姿态误差仍四路 0。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "model.h"
#include "FlightTuning.h"
#include "MotorMixer.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static int four_equal(const MotorMixerOutput *o, int want, const char *what)
{
	if (o->front != want || o->rear != want
		|| o->left != want || o->right != want) {
		printf("FAIL %s pwm=%u/%u/%u/%u want=%d\n", what,
			   o->front, o->rear, o->left, o->right, want);
		return 1;
	}
	return 0;
}

int main(void)
{
	s32 t_low = MotorMixer_ManualThrustQ16(-MOTOR_STICK_MAX);
	s32 t_mid = MotorMixer_ManualThrustQ16(0);
	s32 t_high = MotorMixer_ManualThrustQ16(MOTOR_STICK_MAX);
	MotorMixerOutput o;
	s32 tau[3] = { 0, 0, 0 };

	if (t_low != 0) fail("最低杆总推力不是 0");
	if (t_mid != MOTOR_HOVER_THRUST_Q16) fail("中位总推力不是 mg");
	if (t_high != MOTOR_TOTAL_MAX_Q16) fail("最高杆总推力不是四路上限");
	if (!(t_low < t_mid && t_mid < t_high)) fail("总推力不是单调");

	memset(&o, 0, sizeof(o));
	MotorMixer_AllocateThrust(t_mid, tau, &o);
	if (four_equal(&o, MODEL_HOVER_PWM, "中位 mg")) return 1;

	memset(&o, 0, sizeof(o));
	MotorMixer_AllocateThrust(t_high, tau, &o);
	if (four_equal(&o, MOTOR_PWM_MAX, "最高杆")) return 1;

	// 总推力 ⇄ 共同 PWM/等效油门：与正式混控和手动映射一致。
	if (MotorMixer_CommonPwmFromTotalQ16(t_low) != 0
		|| MotorMixer_CommonPwmFromTotalQ16(t_mid) != MODEL_HOVER_PWM
		|| MotorMixer_CommonPwmFromTotalQ16(t_high) != MOTOR_PWM_MAX)
		fail("共同 PWM 反解不一致");
	if (MotorMixer_ThrottleQ8FromTotalQ16(t_low)
			!= -(s32)MOTOR_STICK_MAX * 256
		|| MotorMixer_ThrottleQ8FromTotalQ16(t_mid) != 0
		|| MotorMixer_ThrottleQ8FromTotalQ16(t_high)
			!= (s32)MOTOR_STICK_MAX * 256)
		fail("等效油门反解端点不一致");
	for (int s = -MOTOR_STICK_MAX; s <= MOTOR_STICK_MAX; s += 37) {
		s32 back = MotorMixer_ThrottleQ8FromTotalQ16(
			MotorMixer_ManualThrustQ16(s));

		if (back < s * 256 - 256 || back > s * 256 + 256) {
			printf("FAIL throttle inverse s=%d back=%d\n", s, back);
			return 1;
		}
	}

	// 手动最低杆：即使有姿态力矩，四路实际也必须为 0。
	tau[0] = 5000;
	tau[1] = -4000;
	tau[2] = 3000;
	memset(&o, 0, sizeof(o));
	MotorMixer_AllocateThrust(0, tau, &o);
	if (four_equal(&o, 0, "零推力带姿态误差")) return 1;
	if (!o.limited) fail("零推力未标记");

	printf("PASS thrust alloc: T=0/mg/max=%d/%d/%d, "
		   "mid/high pwm=%d/%d, zero with torque -> 0\n",
		   t_low, t_mid, t_high, MODEL_HOVER_PWM, MOTOR_PWM_MAX);
	return 0;
}
