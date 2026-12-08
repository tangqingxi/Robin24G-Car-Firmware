/*
 * 目标力矩 → 四路推力 → 四路 PWM 直接分配回归。
 *
 * 覆盖：
 *   1. 零力矩四路等于基础 PWM；
 *   2. 三轴正负方向和未碰限时的直接解算结果；
 *   3. 负推力请求先夹到物理下限再开方；
 *   4. 单路、多路碰限时各自独立截断；
 *   5. 低高油门、基础 PWM 上下限和 PWM 量化；
 *   6. 旧边界用例仍不越界。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "model.h"
#include "MotorMixer.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static s32 round_div(s32 num, s32 den)
{
	if (den <= 0) {
		return 0;
	}
	if (num >= 0) {
		return (num + den / 2) / den;
	}
	return -(((-num) + den / 2) / den);
}

static s32 base_thrust_q16(int base_pwm)
{
	return (s32)(((long long)MODEL_K_PWM_Q30 * base_pwm * base_pwm
				  + 8192LL) >> 14);
}

static s32 clamp_thrust(s32 f)
{
	if (f < MOTOR_THRUST_MIN_Q16) {
		return MOTOR_THRUST_MIN_Q16;
	}
	if (f > MOTOR_THRUST_MAX_Q16) {
		return MOTOR_THRUST_MAX_Q16;
	}
	return f;
}

// 参考 PWM：与分配器相同的 Q16 推力夹紧、PWM² 商和最近整数开方。
static int ref_pwm(s32 f_q16)
{
	long long q = ((long long)clamp_thrust(f_q16) * 16384
				   + MODEL_K_PWM_Q30 / 2) / MODEL_K_PWM_Q30;
	long long best = 0;
	long long best_d = 0x7FFFFFFF;
	long long i;

	for (i = 0; i <= MOTOR_PWM_MAX; i++) {
		long long d = llabs(i * i - q);
		if (d < best_d) {
			best_d = d;
			best = i;
		}
	}
	if (best < MOTOR_PWM_MIN_RUN) {
		best = MOTOR_PWM_MIN_RUN;
	} else if (best > MOTOR_PWM_MAX) {
		best = MOTOR_PWM_MAX;
	}
	return (int)best;
}

static void expected_thrusts(int base_pwm, const s32 tau_q20[3], s32 f[4])
{
	s32 b = base_thrust_q16(base_pwm);
	s32 r = round_div(tau_q20[0] * 2048, MODEL_ARM_ROLL_Q16);
	s32 p = round_div(tau_q20[1] * 2048, MODEL_ARM_PITCH_Q16);
	s32 y = round_div(tau_q20[2] * 1024, MODEL_KAPPA_Q16);

	f[0] = b + p - y;
	f[1] = b - p - y;
	f[2] = b + r + y;
	f[3] = b - r + y;
}

static int expected_limited(const s32 f[4])
{
	int i;

	for (i = 0; i < 4; i++) {
		if (f[i] < MOTOR_THRUST_MIN_Q16
			|| f[i] > MOTOR_THRUST_MAX_Q16) {
			return 1;
		}
	}
	return 0;
}

static int check_solution(int base_pwm, const s32 tau_q20[3],
						  const char *what)
{
	MotorMixerOutput o;
	s32 f[4];
	s32 sum = 0;
	int want_limited;
	int got_limited;
	int i;

	memset(&o, 0, sizeof(o));
	expected_thrusts(base_pwm, tau_q20, f);
	want_limited = expected_limited(f);
	MotorMixer_Allocate(base_pwm, tau_q20, &o);

	got_limited = o.limited ? 1 : 0;
	if (got_limited != want_limited) {
		printf("FAIL %s limited=%d want=%d\n", what,
			   got_limited, want_limited);
		return 1;
	}
	for (i = 0; i < 4; i++) {
		int pwm = i == 0 ? o.front : i == 1 ? o.rear
				  : i == 2 ? o.left : o.right;
		if (o.thrust_q16[i] != f[i]) {
			printf("FAIL %s thrust[%d]=%d want=%d\n", what, i,
				   o.thrust_q16[i], f[i]);
			return 1;
		}
		if (pwm != ref_pwm(f[i])) {
			printf("FAIL %s pwm[%d]=%d want=%d f=%d\n", what, i,
				   pwm, ref_pwm(f[i]), f[i]);
			return 1;
		}
		if (pwm < MOTOR_PWM_MIN_RUN || pwm > MOTOR_PWM_MAX) {
			printf("FAIL %s pwm[%d]=%d 越界\n", what, i, pwm);
			return 1;
		}
		sum += f[i];
	}
	if (sum != 4 * base_thrust_q16(base_pwm)) {
		printf("FAIL %s 请求总推力不等于 4b\n", what);
		return 1;
	}
	return 0;
}

static int check_equal_pwm(const MotorMixerOutput *o, int base, const char *what)
{
	if (o->front != base || o->rear != base
		|| o->left != base || o->right != base) {
		printf("FAIL %s pwm=%u/%u/%u/%u base=%d\n", what,
			   o->front, o->rear, o->left, o->right, base);
		return 1;
	}
	return 0;
}

static int check_direction(int base_pwm, const s32 tau_q20[3],
						   const char *what)
{
	MotorMixerOutput o;

	memset(&o, 0, sizeof(o));
	MotorMixer_Allocate(base_pwm, tau_q20, &o);
	if (tau_q20[0] > 0 && !(o.left > o.right)) {
		printf("FAIL %s roll 正方向 left=%u right=%u\n", what,
			   o.left, o.right);
		return 1;
	}
	if (tau_q20[0] < 0 && !(o.left < o.right)) {
		printf("FAIL %s roll 负方向 left=%u right=%u\n", what,
			   o.left, o.right);
		return 1;
	}
	if (tau_q20[1] > 0 && !(o.front > o.rear)) {
		printf("FAIL %s pitch 正方向 front=%u rear=%u\n", what,
			   o.front, o.rear);
		return 1;
	}
	if (tau_q20[1] < 0 && !(o.front < o.rear)) {
		printf("FAIL %s pitch 负方向 front=%u rear=%u\n", what,
			   o.front, o.rear);
		return 1;
	}
	if (tau_q20[2] > 0
		&& !(o.left > o.front && o.right > o.rear)) {
		printf("FAIL %s yaw 正方向\n", what);
		return 1;
	}
	if (tau_q20[2] < 0
		&& !(o.left < o.front && o.right < o.rear)) {
		printf("FAIL %s yaw 负方向\n", what);
		return 1;
	}
	return 0;
}

int main(void)
{
	static const int bases[] = { 60, 190, 235, 340 };
	s32 tau[3];
	int i;

	// 零力矩：四路等于基础 PWM。
	for (i = 0; i < (int)(sizeof(bases) / sizeof(bases[0])); i++) {
		MotorMixerOutput o;

		memset(&o, 0, sizeof(o));
		memset(tau, 0, sizeof(tau));
		MotorMixer_Allocate(bases[i], tau, &o);
		if (o.limited) return fail("零力矩不应碰限");
		if (check_equal_pwm(&o, bases[i], "零力矩")) return 1;
	}

	// 三轴正负方向。
	for (i = 0; i < 3; i++) {
		memset(tau, 0, sizeof(tau));
		tau[i] = 500;
		if (check_direction(190, tau, "正轴")) return 1;
		tau[i] = -500;
		if (check_direction(190, tau, "负轴")) return 1;
	}

	// 低、中、高油门，小力矩未碰限时逐路等于直接解算。
	for (i = 0; i < (int)(sizeof(bases) / sizeof(bases[0])); i++) {
		tau[0] = 500;
		tau[1] = -300;
		tau[2] = 200;
		if (check_solution(bases[i], tau, "直接解算")) return 1;
	}

	// 负推力请求：低油门 + 大 pitch/yaw，前/后请求为负，先夹下限再开方。
	tau[0] = 0;
	tau[1] = 20000;
	tau[2] = 20000;
	{
		MotorMixerOutput o;

		memset(&o, 0, sizeof(o));
		MotorMixer_Allocate(MOTOR_PWM_MIN_RUN, tau, &o);
		if (!o.limited) return fail("负推力应碰限");
		if (o.thrust_q16[0] >= 0) return fail("前路请求应为负");
		if (o.thrust_q16[1] >= 0) return fail("后路请求应为负");
		if (o.front != MOTOR_PWM_MIN_RUN
			|| o.rear != MOTOR_PWM_MIN_RUN) {
			printf("FAIL 负推力下限 pwm=%u/%u\n", o.front, o.rear);
			return 1;
		}
	}

	// 单路高限：高油门 + 大 roll，仅左路碰上限。
	tau[0] = 20000;
	tau[1] = 0;
	tau[2] = 0;
	{
		MotorMixerOutput o;

		memset(&o, 0, sizeof(o));
		MotorMixer_Allocate(340, tau, &o);
		if (!o.limited) return fail("单路高限应碰限");
		if (o.left != MOTOR_PWM_MAX) {
			printf("FAIL 单路高限 left=%u\n", o.left);
			return 1;
		}
		if (o.front != ref_pwm(o.thrust_q16[0])
			|| o.rear != ref_pwm(o.thrust_q16[1])
			|| o.right != ref_pwm(o.thrust_q16[3])) {
			return fail("单路高限不应影响其它路");
		}
	}

	// 多路同时碰限：高油门 + 大 pitch/yaw，四路各自独立截断。
	tau[0] = 0;
	tau[1] = 20000;
	tau[2] = 20000;
	{
		MotorMixerOutput o;
		int channels = 0;

		memset(&o, 0, sizeof(o));
		MotorMixer_Allocate(340, tau, &o);
		if (!o.limited) return fail("多路碰限应置位");
		if (o.front == MOTOR_PWM_MIN_RUN) channels++;
		if (o.rear == MOTOR_PWM_MIN_RUN) channels++;
		if (o.left == MOTOR_PWM_MAX) channels++;
		if (o.right == MOTOR_PWM_MAX) channels++;
		if (channels < 3) {
			printf("FAIL 多路截断不足 channels=%d\n", channels);
			return 1;
		}
	}

	// 基础 PWM 上下限和旧边界用例。
	tau[0] = 0;
	tau[1] = 0;
	tau[2] = 0;
	{
		MotorMixerOutput o;

		memset(&o, 0, sizeof(o));
		MotorMixer_Allocate(0, tau, &o);
		if (check_equal_pwm(&o, MOTOR_PWM_MIN_RUN, "低基础 PWM")) return 1;
		memset(&o, 0, sizeof(o));
		MotorMixer_Allocate(500, tau, &o);
		if (check_equal_pwm(&o, MOTOR_PWM_MAX, "高基础 PWM")) return 1;
	}
	tau[0] = -1305;
	tau[1] = 26894;
	tau[2] = -61834;
	if (check_solution(235, tau, "旧边界 235")) return 1;

	// 未碰限时 PWM 量化误差不超过 57 Q16（约 0.00087 N）。
	{
		s32 max_err = 0;

		tau[0] = 500;
		tau[1] = -300;
		tau[2] = 200;
		for (i = 0; i < (int)(sizeof(bases) / sizeof(bases[0])); i++) {
			MotorMixerOutput o;
			int k;

			memset(&o, 0, sizeof(o));
			MotorMixer_Allocate(bases[i], tau, &o);
			for (k = 0; k < 4; k++) {
				int pwm = k == 0 ? o.front : k == 1 ? o.rear
						  : k == 2 ? o.left : o.right;
				s32 err;

				// 碰限通道的 PWM 停在物理边界，不参与量化误差统计。
				if (o.thrust_q16[k] < MOTOR_THRUST_MIN_Q16
					|| o.thrust_q16[k] > MOTOR_THRUST_MAX_Q16) {
					continue;
				}
				err = base_thrust_q16(pwm) - o.thrust_q16[k];
				if (err < 0) err = -err;
				if (err > max_err) max_err = err;
			}
		}
		if (max_err > 57) {
			printf("FAIL PWM 量化误差 %d Q16\n", max_err);
			return 1;
		}
	}

	printf("PASS direct allocator: unclamped direct solve, negative thrust, "
		   "single/multi clamps, low/high throttle\n");
	return 0;
}
