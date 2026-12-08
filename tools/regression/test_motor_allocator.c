/*
 * 目标力矩 → 四路推力 → 四路 PWM 分配器回归。
 *
 * 覆盖：
 *   1. 零力矩时四路等于基础 PWM；
 *   2. roll/pitch/yaw 三轴正负方向；
 *   3. 未饱和时退让权重 w 不影响输出；
 *   4. 饱和时 w=0/0.5/0.8/1 的固定退让路径；
 *   5. 第一段中间可行、第一段无解转第二段；
 *   6. 真实边界用例 235 PWM / 特定力矩；
 *   7. 高低油门、电机上下界、取整前总推力守恒；
 *   7. 整数开方取整与 PWM 量化误差。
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

static s32 base_thrust_q16(int base_pwm)
{
	return (s32)(((long long)MODEL_K_PWM_Q30 * base_pwm * base_pwm
				  + 8192LL) >> 14);
}

static int thrust_to_pwm(s32 f_q16)
{
	long long num = (long long)f_q16 * 16384 + MODEL_K_PWM_Q30 / 2;
	long long q = num / MODEL_K_PWM_Q30;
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
	return (int)best;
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

static int check_conservation(const MotorMixerOutput *o, int base,
							  const char *what)
{
	s32 want = 4 * base_thrust_q16(base);
	s32 got = o->thrust_q16[0] + o->thrust_q16[1]
			+ o->thrust_q16[2] + o->thrust_q16[3];

	if (got - want > 8 || want - got > 8) {
		printf("FAIL %s thrust sum=%d want=%d\n", what, got, want);
		return 1;
	}
	return 0;
}

static int check_bounds(const MotorMixerOutput *o, const char *what)
{
	int i;

	for (i = 0; i < 4; i++) {
		// 允许 2 个 Q16 LSB 的末端量化误差。
		if (o->thrust_q16[i] < MOTOR_THRUST_MIN_Q16 - 2
			|| o->thrust_q16[i] > MOTOR_THRUST_MAX_Q16 + 2) {
			printf("FAIL %s thrust[%d]=%d\n", what, i, o->thrust_q16[i]);
			return 1;
		}
	}
	if (o->front < MOTOR_PWM_MIN_RUN || o->front > MOTOR_PWM_MAX
		|| o->rear < MOTOR_PWM_MIN_RUN || o->rear > MOTOR_PWM_MAX
		|| o->left < MOTOR_PWM_MIN_RUN || o->left > MOTOR_PWM_MAX
		|| o->right < MOTOR_PWM_MIN_RUN || o->right > MOTOR_PWM_MAX) {
		printf("FAIL %s pwm out of range %u/%u/%u/%u\n", what,
			   o->front, o->rear, o->left, o->right);
		return 1;
	}
	return 0;
}

static s32 g_max_quant;

static int check_quantization(const MotorMixerOutput *o, const char *what)
{
	int i;

	for (i = 0; i < 4; i++) {
		int pwm = i == 0 ? o->front : i == 1 ? o->rear
				  : i == 2 ? o->left : o->right;
		s32 recon = base_thrust_q16(pwm);
		s32 d = recon - o->thrust_q16[i];

		if (d < 0) d = -d;
		if (d > g_max_quant) g_max_quant = d;
		if (pwm != thrust_to_pwm(o->thrust_q16[i])) {
			printf("FAIL %s pwm[%d]=%d ref=%d\n", what, i, pwm,
				   thrust_to_pwm(o->thrust_q16[i]));
			return 1;
		}
	}
	return 0;
}

int main(void)
{
	MotorMixerOutput o;
	s32 tau[3];
	int bases[5] = {45, 60, 190, 340, 400};
	unsigned short yaw0, yaw1, yaw2, yaw_half;
	unsigned short rp0, rp1, rp2, rp_half;
	int i;

	/* 1. 零力矩：四路等于基础 PWM，总推力守恒。 */
	for (i = 0; i < 5; i++) {
		int base = bases[i];

		tau[0] = 0; tau[1] = 0; tau[2] = 0;
		MotorMixer_Allocate(base, tau, 26214, &o);
		if (check_equal_pwm(&o, base, "zero torque")) return 1;
		if (check_conservation(&o, base, "zero torque")) return 1;
		if (check_bounds(&o, "zero torque")) return 1;
		if (check_quantization(&o, "zero torque")) return 1;
		if (o.limited || o.segment != 0) {
			return fail("zero torque should be full allocation");
		}
	}

	/* 1b. 边界回归：基础 235，τ=[-1305,26894,-61834]，默认 w。
	 * 旧 ceil 在 q 为偶数且仍有余额时少退一档，开方前会出现
	 * 34936 Q16 > 上限 34932。修复后四路都必须严格落在边界内。 */
	tau[0] = -1305; tau[1] = 26894; tau[2] = -61834;
	MotorMixer_Allocate(235, tau, 26214, &o);
	if (!o.limited) return fail("boundary 235 expected saturation");
	for (i = 0; i < 4; i++) {
		if (o.thrust_q16[i] < MOTOR_THRUST_MIN_Q16
			|| o.thrust_q16[i] > MOTOR_THRUST_MAX_Q16) {
			printf("FAIL boundary 235 thrust[%d]=%d min=%d max=%d",
				   i, o.thrust_q16[i], MOTOR_THRUST_MIN_Q16,
				   MOTOR_THRUST_MAX_Q16);
			putchar(10);
			return 1;
		}
	}
	if (o.thrust_q16[0] < MOTOR_THRUST_MAX_Q16 - 2) {
		return fail("boundary upper not hit");
	}
	if (check_conservation(&o, 235, "boundary 235")) return 1;
	printf("PASS boundary 235: s_rp=%u s_yaw=%u thrust=%d/%d/%d/%d",
		   o.s_rp_q15, o.s_yaw_q15,
		   o.thrust_q16[0], o.thrust_q16[1],
		   o.thrust_q16[2], o.thrust_q16[3]);
	putchar(10);

	/* 2. 三轴正负方向。 */
	tau[0] = 2000; tau[1] = 0; tau[2] = 0;
	MotorMixer_Allocate(190, tau, 26214, &o);
	if (!(o.left > o.right && o.front == o.rear)) {
		return fail("roll sign");
	}
	tau[0] = -2000;
	MotorMixer_Allocate(190, tau, 26214, &o);
	if (!(o.left < o.right && o.front == o.rear)) {
		return fail("roll sign neg");
	}
	tau[0] = 0; tau[1] = 2000; tau[2] = 0;
	MotorMixer_Allocate(190, tau, 26214, &o);
	if (!(o.front > o.rear && o.left == o.right)) {
		return fail("pitch sign");
	}
	tau[1] = -2000;
	MotorMixer_Allocate(190, tau, 26214, &o);
	if (!(o.front < o.rear && o.left == o.right)) {
		return fail("pitch sign neg");
	}
	tau[1] = 0; tau[2] = 1000;
	MotorMixer_Allocate(190, tau, 26214, &o);
	if (!((int)o.left + o.right > (int)o.front + o.rear
		  && o.front == o.rear && o.left == o.right)) {
		return fail("yaw sign");
	}
	tau[2] = -1000;
	MotorMixer_Allocate(190, tau, 26214, &o);
	if (!((int)o.left + o.right < (int)o.front + o.rear)) {
		return fail("yaw sign neg");
	}

	/* 3. 未饱和时 w 不影响输出。 */
	tau[0] = 1000; tau[1] = -1000; tau[2] = 500;
	MotorMixer_Allocate(190, tau, 0, &o);
	if (o.limited) return fail("small torque saturated");
	{
		MotorMixerOutput ref = o;
		int ws[4] = {0, 16384, 26214, 32768};

		for (i = 0; i < 4; i++) {
			MotorMixer_Allocate(190, tau, ws[i], &o);
			if (o.front != ref.front || o.rear != ref.rear
				|| o.left != ref.left || o.right != ref.right) {
				return fail("w changed unsaturated output");
			}
		}
	}

	/* 4. 饱和时 w=0/0.5/0.8/1 的固定退让路径。
	 * pitch 与 yaw 同时接近边界，第一段中间可行。 */
	tau[0] = 0; tau[1] = 5000; tau[2] = 5000;
	MotorMixer_Allocate(190, tau, 0, &o);
	if (!o.limited) return fail("expected saturation");
	rp0 = o.s_rp_q15; yaw0 = o.s_yaw_q15;
	if (check_bounds(&o, "w=0 bounds")) return 1;
	if (check_conservation(&o, 190, "w=0 conservation")) return 1;

	MotorMixer_Allocate(190, tau, 16384, &o);
	if (!o.limited) return fail("expected saturation at w=0.5");
	rp_half = o.s_rp_q15; yaw_half = o.s_yaw_q15;

	MotorMixer_Allocate(190, tau, 26214, &o);
	rp1 = o.s_rp_q15; yaw1 = o.s_yaw_q15;
	if (check_bounds(&o, "w=0.8 bounds")) return 1;
	if (check_conservation(&o, 190, "w=0.8 conservation")) return 1;

	MotorMixer_Allocate(190, tau, 32768, &o);
	if (!o.limited) return fail("expected saturation at w=1");
	rp2 = o.s_rp_q15; yaw2 = o.s_yaw_q15;
	if (check_bounds(&o, "w=1 bounds")) return 1;
	if (check_conservation(&o, 190, "w=1 conservation")) return 1;

	if (!(rp2 >= rp1 && rp1 >= rp_half && rp_half >= rp0
		  && yaw0 >= yaw_half && yaw_half >= yaw1 && yaw1 >= yaw2)) {
		printf("FAIL priority order rp=%u/%u/%u/%u yaw=%u/%u/%u/%u",
			   rp0, rp_half, rp1, rp2, yaw0, yaw_half, yaw1, yaw2);
		putchar(10);
		return 1;
	}
	if (rp0 == rp2 && yaw0 == yaw2) {
		return fail("priority weight had no effect");
	}
	printf("PASS saturation priority: rp=%u/%u/%u/%u yaw=%u/%u/%u/%u",
		   rp0, rp_half, rp1, rp2, yaw0, yaw_half, yaw1, yaw2);
	putchar(10);

	/* w=0：第一段（先减 roll/pitch）无解，转到第二段（保持 s_rp=0 再减 yaw）。 */
	if (!(rp0 == 0 && yaw0 > 0 && yaw0 < 32768)) {
		return fail("w=0 second segment path");
	}
	/* w=0.8：第一段中间可行，yaw 和 roll/pitch 都大于零。 */
	if (!(rp1 > 24576 && yaw1 > 0)) {
		return fail("w=0.8 first segment middle");
	}
	MotorMixer_Allocate(190, tau, 26214, &o);
	if (o.segment != 1) return fail("w=0.8 segment field");
	/* w=1：第一段先减 yaw，roll/pitch 保持满量。 */
	if (!(rp2 == 32768 && yaw2 > 0)) {
		return fail("w=1 first segment");
	}

	/* 5. 第一段无解转第二段：大 pitch、w=0.8。 */
	tau[0] = 0; tau[1] = 20000; tau[2] = 0;
	MotorMixer_Allocate(190, tau, 26214, &o);
	if (!o.limited) return fail("expected second-segment saturation");
	if (!(o.s_yaw_q15 == 0 && o.s_rp_q15 < 24576 && o.segment == 2)) {
		printf("FAIL second segment rp=%u yaw=%u", o.s_rp_q15, o.s_yaw_q15);
		putchar(10);
		return 1;
	}
	if (o.thrust_q16[1] > MOTOR_THRUST_MIN_Q16 + 2) {
		return fail("second segment lower not hit");
	}
	if (check_bounds(&o, "second segment bounds")) return 1;
	if (check_conservation(&o, 190, "second segment conservation")) return 1;

	/* 6. 高低油门、边界和守恒。 */
	{
		int hi_lo[2] = {60, 340};

		for (i = 0; i < 2; i++) {
			tau[0] = 3000; tau[1] = -2000; tau[2] = 1500;
			MotorMixer_Allocate(hi_lo[i], tau, 26214, &o);
			if (check_bounds(&o, "hi/lo throttle")) return 1;
			if (check_conservation(&o, hi_lo[i], "hi/lo")) return 1;
			if (check_quantization(&o, "hi/lo")) return 1;
		}
	}

	/* 7. 量化误差报告（Q16 与 N）。 */
	printf("PASS allocator: max PWM quantization error %d Q16 (%.6f N)\n",
		   g_max_quant, (double)g_max_quant / 65536.0);
	return 0;
}
