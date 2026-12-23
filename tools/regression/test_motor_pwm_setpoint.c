/*
 * MotorPwmSetpoint 主机回归。
 *
 * 覆盖：
 *   - 四路不同推力得到对应 PWM，前、后、左、右通道不乱序；
 *   - 零推力、负推力、最小运行值 45、上限 400；
 *   - 单路超界时其余三路仍独立换算；
 *   - 总推力为零但分配器有非零力矩请求时，四路 PWM 仍为零；
 *   - 分配无效、总推力为负、电机模型非法时四路清零。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "MotorPwmSetpoint.h"
#include "MotorMixer.h"
#include "model.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	exit(1);
}

static int __attribute__((unused)) near_i(int a, int b, int tol)
{
	int d = a - b;

	return d <= tol && d >= -tol;
}

static int __attribute__((unused)) expected_pwm(s32 thrust_q16)
{
	double k_pwm = MODEL_K_PWM_Q30 / 1073741824.0;  // 2^30
	double f_n = thrust_q16 / 65536.0;
	int p;

	if (thrust_q16 <= 0) return 0;
	p = (int)lround(sqrt(f_n / k_pwm));
	if (p < MOTOR_PWM_MIN_RUN) p = MOTOR_PWM_MIN_RUN;
	if (p > MOTOR_PWM_MAX) p = MOTOR_PWM_MAX;
	return p;
}

static void set_alloc(ControlAllocatorOutput *a, s32 f0, s32 f1,
					  s32 f2, s32 f3, u8 feasible)
{
	memset(a, 0, sizeof(*a));
	a->valid = 1;
	a->feasible = feasible;
	a->thrust_q16[0] = f0;
	a->thrust_q16[1] = f1;
	a->thrust_q16[2] = f2;
	a->thrust_q16[3] = f3;
}

static void check_pwm(const MotorMixerOutput *o, int p0, int p1, int p2,
					  int p3, const char *what)
{
	if (o->front != p0 || o->rear != p1 || o->left != p2
		|| o->right != p3) {
		printf("FAIL %s pwm=%u/%u/%u/%u want=%d/%d/%d/%d\n", what,
			   o->front, o->rear, o->left, o->right, p0, p1, p2, p3);
		exit(1);
	}
}

int main(void)
{
	ControlAllocatorOutput a;
	MotorMixerOutput out;

#if MODEL_MASS_MG == 0
	// 质量为零时电机推力系数非法，任何正推力请求都必须失败并清零。
	set_alloc(&a, 10000, 0, 0, 0, 1);
	if (MotorPwmSetpoint_Update(&a, 10000, &out))
		fail("invalid model status");
	check_pwm(&out, 0, 0, 0, 0, "invalid model");
	printf("PASS motor pwm setpoint: invalid model -> zero\n");
	return 0;
#else
	const s32 k = (s32)MODEL_K_PWM_Q30;
	const s32 pwm45_thrust = (k * MOTOR_PWM_MIN_RUN * MOTOR_PWM_MIN_RUN
							  + 8192) >> 14;

	// 1. 四路不同推力，通道顺序必须对应前、后、左、右。
	set_alloc(&a, 5000, 10000, 15000, 20000, 1);
	if (!MotorPwmSetpoint_Update(&a, 50000, &out))
		fail("four-channel valid");
	{
		int e0 = expected_pwm(a.thrust_q16[0]);
		int e1 = expected_pwm(a.thrust_q16[1]);
		int e2 = expected_pwm(a.thrust_q16[2]);
		int e3 = expected_pwm(a.thrust_q16[3]);

		if (!near_i(out.front, e0, 1) || !near_i(out.rear, e1, 1)
			|| !near_i(out.left, e2, 1)
			|| !near_i(out.right, e3, 1)) {
			printf("FAIL channel pwm=%u/%u/%u/%u want=%d/%d/%d/%d\n",
				   out.front, out.rear, out.left, out.right,
				   e0, e1, e2, e3);
			fail("channel order");
		}
		for (int i = 0; i < 4; i++) {
			if (out.thrust_q16[i] != a.thrust_q16[i])
				fail("diagnostic thrust");
		}
	}

	// 2. 零推力：四路 0，不标记限幅。
	set_alloc(&a, 0, 0, 0, 0, 1);
	if (!MotorPwmSetpoint_Update(&a, 0, &out)) fail("zero valid");
	check_pwm(&out, 0, 0, 0, 0, "zero thrust");
	if (out.limited) fail("zero thrust limited");

	// 3. 负推力：该路 PWM 0，并标记 limited；其他路独立。
	set_alloc(&a, -100, 10000, 0, 0, 0);
	if (!MotorPwmSetpoint_Update(&a, 10000, &out)) fail("negative valid");
	if (out.front != 0 || !out.limited) fail("negative channel");
	if (out.rear == 0) fail("negative other channel independent");

	// 4. 正推力低于最小运行值：夹到 45 并标记。
	set_alloc(&a, 1, 0, 0, 0, 1);
	if (!MotorPwmSetpoint_Update(&a, 1, &out)) fail("small valid");
	if (out.front != MOTOR_PWM_MIN_RUN || !out.limited)
		fail("minimum run clamp");

	// 5. 最近整数：约 0.006897 N（推力整数 452）应输出 46，而不是 45。
	set_alloc(&a, 452, 0, 0, 0, 1);
	if (!MotorPwmSetpoint_Update(&a, 452, &out))
		fail("half boundary valid");
	if (out.front != 46) {
		printf("FAIL half boundary pwm=%u want=46\n", out.front);
		fail("nearest integer pwm");
	}

	// 6. 最小运行值边界与最大上限。
	set_alloc(&a, pwm45_thrust, 0, 0, 0, 1);
	if (!MotorPwmSetpoint_Update(&a, pwm45_thrust, &out))
		fail("min boundary valid");
	if (out.front != MOTOR_PWM_MIN_RUN) fail("min boundary");

	set_alloc(&a, MOTOR_THRUST_MAX_Q16, 0, 0, 0, 1);
	if (!MotorPwmSetpoint_Update(&a, MOTOR_THRUST_MAX_Q16, &out))
		fail("max boundary valid");
	if (out.front != MOTOR_PWM_MAX) fail("max boundary");

	// 6. 单路超上限：该路 400，其余三路仍按各自推力换算。
	set_alloc(&a, MOTOR_THRUST_MAX_Q16 + 1000, 5000, 10000, 15000, 0);
	if (!MotorPwmSetpoint_Update(&a, 200000, &out))
		fail("over limit valid");
	if (out.front != MOTOR_PWM_MAX || !out.limited)
		fail("over limit channel");
	if (!near_i(out.rear, expected_pwm(5000), 1)
		|| !near_i(out.left, expected_pwm(10000), 1)
		|| !near_i(out.right, expected_pwm(15000), 1))
		fail("over limit other channels");

	// 7. 总推力为 0：即使分配器给出非零推力请求，四路 PWM 也必须为 0。
	set_alloc(&a, 1000, 2000, 3000, 4000, 1);
	if (!MotorPwmSetpoint_Update(&a, 0, &out)) fail("zero total valid");
	check_pwm(&out, 0, 0, 0, 0, "zero total");
	if (!out.limited) fail("zero total limited");

	// 8. 分配无效或总推力为负：四路清零。
	memset(&a, 0, sizeof(a));
	a.thrust_q16[0] = 10000;
	if (MotorPwmSetpoint_Update(&a, 10000, &out))
		fail("invalid alloc status");
	check_pwm(&out, 0, 0, 0, 0, "invalid alloc");
	if (!out.limited) fail("invalid alloc limited");

	set_alloc(&a, 1000, 1000, 1000, 1000, 1);
	if (MotorPwmSetpoint_Update(&a, -1, &out))
		fail("negative total status");
	check_pwm(&out, 0, 0, 0, 0, "negative total");

	// 9. 极大正推力直接取 400，不进入乘法。
	set_alloc(&a, 2147483647, 0, 0, 0, 0);
	if (!MotorPwmSetpoint_Update(&a, 2147483647, &out))
		fail("huge valid");
	if (out.front != MOTOR_PWM_MAX || !out.limited)
		fail("huge thrust clamp");

	// 10. 扫描全部可表示的正推力到单路上限，与主机高精度平方根比较。
	for (s32 f = 1; f <= MOTOR_THRUST_MAX_Q16; f++) {
		int want = expected_pwm(f);
		u8 ok;

		set_alloc(&a, f, 0, 0, 0, 1);
		ok = MotorPwmSetpoint_Update(&a, f, &out);
		if (!ok || out.front != want) {
			printf("FAIL sweep f=%d pwm=%u want=%d ok=%u\n",
				   f, out.front, want, ok);
			fail("nearest pwm sweep");
		}
	}

	printf("PASS motor pwm setpoint: channels/zero/negative/min/max/"
		   "zero-total/invalid/nearest sweep\n");
#endif
	return 0;
}
