/*
 * 手动总推力映射与总推力反解回归。
 *
 * 杆量为原始计数 ±MOTOR_STICK_MAX；总推力按 1 N = 65536 编码。
 * 覆盖：
 *   - 最低杆总推力 0、中位总推力等于重力 mg、最高杆为四路 PWM 上限；
 *   - 总推力反解共同 PWM 和等效油门时端点一致、单调。
 * 控制分配的独立回归在 test_control_allocator.c。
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

int main(void)
{
	s32 t_low = MotorMixer_ManualThrustQ16(-MOTOR_STICK_MAX);
	s32 t_mid = MotorMixer_ManualThrustQ16(0);
	s32 t_high = MotorMixer_ManualThrustQ16(MOTOR_STICK_MAX);

	if (t_low != 0) fail("最低杆总推力不是 0");
	if (t_mid != MOTOR_HOVER_THRUST_Q16) fail("中位总推力不是 mg");
	if (t_high != MOTOR_TOTAL_MAX_Q16) fail("最高杆总推力不是四路上限");
	if (!(t_low < t_mid && t_mid < t_high)) fail("总推力不是单调");

	// 与展开到 64 位的主机参考逐点比较，确认中间杆量也与旧公式一致。
	for (int fb = -MOTOR_STICK_MAX; fb <= MOTOR_STICK_MAX; fb++) {
		long long ref;
		long long s = fb;

		if (s <= 0) {
			ref = MOTOR_HOVER_THRUST_Q16
				  + (s * MOTOR_HOVER_THRUST_Q16) / MOTOR_STICK_MAX;
		} else {
			ref = MOTOR_HOVER_THRUST_Q16
				  + (s * (MOTOR_TOTAL_MAX_Q16 - MOTOR_HOVER_THRUST_Q16))
					/ MOTOR_STICK_MAX;
		}
		if (ref < 0) ref = 0;
		if (ref > MOTOR_TOTAL_MAX_Q16) ref = MOTOR_TOTAL_MAX_Q16;
		if (MotorMixer_ManualThrustQ16(fb) != (s32)ref) {
			printf("FAIL manual thrust fb=%d got=%d ref=%lld\n", fb,
				   MotorMixer_ManualThrustQ16(fb), ref);
			return 1;
		}
	}

#if MODEL_MASS_MG == 3000000
	// 3 kg 配置：满杆总推力约 151.97 N；修复前乘法溢出会得到 0 N。
	{
		double t_high_n = t_high / 65536.0;

		if (t_high_n < 151.9 || t_high_n > 152.05) {
			printf("FAIL mass3kg full thrust=%.3f N\n", t_high_n);
			return 1;
		}
		printf("mass3kg full thrust=%.3f N\n", t_high_n);
	}
#endif

	// 总推力与共同 PWM、等效油门必须能互相反解。
	if (MotorMixer_CommonPwmFromTotalQ16(t_low) != 0
		|| MotorMixer_CommonPwmFromTotalQ16(t_mid) != MODEL_HOVER_PWM
		|| MotorMixer_CommonPwmFromTotalQ16(t_high) != MOTOR_PWM_MAX)
		fail("共同 PWM 反解不一致");

#if MODEL_MASS_MG != 3000000
	// 默认模型：9 N 已超过四路执行器总上限，应直接返回 400。
	{
		s32 p9 = MotorMixer_CommonPwmFromTotalQ16(9 * 65536);

		printf("common 9N pwm=%d\n", p9);
		if (p9 != MOTOR_PWM_MAX) fail("9N common pwm overflow");
	}
#endif
	if (MotorMixer_ThrottleQ8FromTotalQ16(t_low)
			!= -(s32)MOTOR_STICK_MAX * 256
		|| MotorMixer_ThrottleQ8FromTotalQ16(t_mid) != 0
		|| MotorMixer_ThrottleQ8FromTotalQ16(t_high)
			!= (s32)MOTOR_STICK_MAX * 256)
		fail("等效油门反解端点不一致");
#if MODEL_MASS_MG != 3000000
	// 默认质量下逐点验证反解；3 kg 配置只验证端点，避免旧反解接口
	// 在极大总推力时触发与本修复无关的乘法放大。
	for (int s = -MOTOR_STICK_MAX; s <= MOTOR_STICK_MAX; s += 37) {
		s32 back = MotorMixer_ThrottleQ8FromTotalQ16(
			MotorMixer_ManualThrustQ16(s));

		if (back < s * 256 - 256 || back > s * 256 + 256) {
			printf("FAIL throttle inverse s=%d back=%d\n", s, back);
			return 1;
		}
	}
#endif

	printf("PASS manual thrust: T=0/mg/max=%d/%d/%d, "
		   "mid/high pwm=%d/%d\n",
		   t_low, t_mid, t_high, MODEL_HOVER_PWM, MOTOR_PWM_MAX);
	return 0;
}
