/*
 * 角加速度环 → 目标力矩接口主机回归。
 *
 * 覆盖：
 *   1. 零误差；
 *   2. 三轴正负号和独立 Kp；
 *   3. 角加速度限幅；
 *   4. 三轴惯量不同的 τ 结果（惯量来自 flight/model.h）；
 *   5. 手算用例 α=(5,-4,0) rad/s²，按 model.h 惯量核对 τ；
 *   6. 定点舍入（0.5 个 Q20 LSB 的半数情况）；
 *   7. 惯量缺失时 τ 清零。
 * 同一源码可通过 -DMODEL_INERTIA_*_Q20=... 覆盖惯量，验证模型参数
 * 变化会改变目标力矩。所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightConfig.h"
#include "model.h"
#include "RateTorque.h"

#if (MODEL_INERTIA_ROLL_Q20 > 0) && (MODEL_INERTIA_PITCH_Q20 > 0) \
	&& (MODEL_INERTIA_YAW_Q20 > 0)
#define EXPECT_INERTIA_VALID 1
#else
#define EXPECT_INERTIA_VALID 0
#endif

static int fail(const char *what, int axis, long long got, long long want)
{
	printf("FAIL %s axis=%d got=%lld want=%lld\n", what, axis, got, want);
	return 1;
}

static int check_alpha(const RateTorque *rt, const s32 want[3], const char *what)
{
	int i;

	for (i = 0; i < 3; i++) {
		if (rt->alpha_cmd[i] != want[i]) {
			return fail(what, i, rt->alpha_cmd[i], want[i]);
		}
	}
	return 0;
}

static int check_tau(const RateTorque *rt, const s32 want[3], const char *what)
{
	int i;

	for (i = 0; i < 3; i++) {
		if (rt->tau_cmd[i] != want[i]) {
			return fail(what, i, rt->tau_cmd[i], want[i]);
		}
	}
	return 0;
}

/* α=0.5 rad/s² 时，τ_Q20 = J_Q20/2，按远离零方向四舍五入。 */
static s32 half_inertia_round(s32 j_q20)
{
	return (j_q20 + 1) / 2;
}

int main(void)
{
	RateTorque rt;
	int target[3];
	int gyro[3];
	s32 want_alpha[3];
	s32 want_tau[3];
	s32 tau_hand[3] = {0, 0, 0};
	long long tau_x;
	long long tau_y;

	memset(&rt, 0, sizeof(rt));
	RateTorque_Init(&rt);
	if (rt.inertia_valid != EXPECT_INERTIA_VALID) {
		printf("FAIL inertia_valid=%u expect=%u\n",
			   rt.inertia_valid, EXPECT_INERTIA_VALID);
		return 1;
	}
	if (rt.tau_calibrated != (MODEL_INERTIA_CALIBRATED ? 1u : 0u)) {
		printf("FAIL tau_calibrated=%u\n", rt.tau_calibrated);
		return 1;
	}

	/* 1. 零误差：α 和 τ 都必须为零。 */
	target[0] = 100; target[1] = -200; target[2] = 300;
	gyro[0] = 100; gyro[1] = -200; gyro[2] = 300;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = 0; want_alpha[1] = 0; want_alpha[2] = 0;
	want_tau[0] = 0; want_tau[1] = 0; want_tau[2] = 0;
	if (check_alpha(&rt, want_alpha, "zero alpha")) return 1;
	if (check_tau(&rt, want_tau, "zero tau")) return 1;

	/* 2. 三轴正负号与独立 Kp：err=(1,-1,1) rad/s。
	 *    roll/pitch Kp=4 1/s，yaw Kp=2 1/s。 */
	target[0] = 1024; target[1] = -1024; target[2] = 1024;
	gyro[0] = 0; gyro[1] = 0; gyro[2] = 0;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = 4 * 65536;
	want_alpha[1] = -4 * 65536;
	want_alpha[2] = 2 * 65536;
	if (check_alpha(&rt, want_alpha, "sign alpha")) return 1;
	if (EXPECT_INERTIA_VALID) {
		/* τ_Q20 = J_Q20 × α_Q16 / 65536。 */
		want_tau[0] = 4 * MODEL_INERTIA_ROLL_Q20;
		want_tau[1] = -4 * MODEL_INERTIA_PITCH_Q20;
		want_tau[2] = 2 * MODEL_INERTIA_YAW_Q20;
		if (check_tau(&rt, want_tau, "sign tau")) return 1;
	} else {
		want_tau[0] = 0; want_tau[1] = 0; want_tau[2] = 0;
		if (check_tau(&rt, want_tau, "missing inertia tau")) return 1;
	}

	/* 3. 角加速度限幅：err=100 rad/s，三轴限幅到 ±32 rad/s²。 */
	target[0] = 102400; target[1] = -102400; target[2] = 102400;
	gyro[0] = 0; gyro[1] = 0; gyro[2] = 0;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = FLIGHT_ALPHA_LIMIT_Q16;
	want_alpha[1] = -FLIGHT_ALPHA_LIMIT_Q16;
	want_alpha[2] = FLIGHT_ALPHA_LIMIT_Q16;
	if (check_alpha(&rt, want_alpha, "alpha limit")) return 1;

	/* 4. 手算用例：err=(1.25,-1,0) rad/s → α=(5,-4,0) rad/s²。
	 *    model.h 默认惯量 Q20 为 37/63/94，τ_Q20 = (185,-252,0)。
	 *    测试可用 -DMODEL_INERTIA_*_Q20 覆盖，期望值随宏自动变化。 */
	target[0] = 1280; target[1] = -1024; target[2] = 0;
	gyro[0] = 0; gyro[1] = 0; gyro[2] = 0;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = 5 * 65536;
	want_alpha[1] = -4 * 65536;
	want_alpha[2] = 0;
	if (check_alpha(&rt, want_alpha, "hand alpha")) return 1;
	if (EXPECT_INERTIA_VALID) {
		tau_hand[0] = 5 * MODEL_INERTIA_ROLL_Q20;
		tau_hand[1] = -4 * MODEL_INERTIA_PITCH_Q20;
		tau_hand[2] = 0;
		if (check_tau(&rt, tau_hand, "hand tau")) return 1;
		tau_x = rt.tau_cmd[0];
		tau_y = rt.tau_cmd[1];
		/* 与模型值比较，允许 2 个 Q20 LSB 的量化误差。 */
		if (tau_x < tau_hand[0] - 2 || tau_x > tau_hand[0] + 2) {
			return fail("hand tau x Nm", 0, tau_x, tau_hand[0]);
		}
		if (tau_y < tau_hand[1] - 2 || tau_y > tau_hand[1] + 2) {
			return fail("hand tau y Nm", 1, tau_y, tau_hand[1]);
		}
	}

	/* 5. 三轴惯量不同：α=(1,1,1) rad/s² 时 τ 应分别为三轴惯量。 */
	target[0] = 256; target[1] = 256; target[2] = 512;
	gyro[0] = 0; gyro[1] = 0; gyro[2] = 0;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = 65536;
	want_alpha[1] = 65536;
	want_alpha[2] = 65536;
	if (check_alpha(&rt, want_alpha, "unit alpha")) return 1;
	if (EXPECT_INERTIA_VALID) {
		want_tau[0] = MODEL_INERTIA_ROLL_Q20;
		want_tau[1] = MODEL_INERTIA_PITCH_Q20;
		want_tau[2] = MODEL_INERTIA_YAW_Q20;
		if (check_tau(&rt, want_tau, "different inertia tau")) return 1;
	}

	/* 6. 定点舍入：α=0.5 rad/s² → τ=J_Q20/2。
	 *    默认 roll 惯量 37 时为 18.5，远离零舍入为 19；负半 LSB 为 -19。 */
	target[0] = 128; target[1] = 0; target[2] = 0;
	gyro[0] = 0; gyro[1] = 0; gyro[2] = 0;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = 32768;
	want_alpha[1] = 0;
	want_alpha[2] = 0;
	if (check_alpha(&rt, want_alpha, "round alpha")) return 1;
	if (EXPECT_INERTIA_VALID) {
		want_tau[0] = half_inertia_round(MODEL_INERTIA_ROLL_Q20);
		if (rt.tau_cmd[0] != want_tau[0]) {
			return fail("round half up", 0, rt.tau_cmd[0], want_tau[0]);
		}
	}
	target[0] = -128;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = -32768;
	if (check_alpha(&rt, want_alpha, "round alpha neg")) return 1;
	if (EXPECT_INERTIA_VALID) {
		want_tau[0] = -half_inertia_round(MODEL_INERTIA_ROLL_Q20);
		if (rt.tau_cmd[0] != want_tau[0]) {
			return fail("round half down", 0, rt.tau_cmd[0], want_tau[0]);
		}
	}

	/* 7. 控制无效清理：α/τ 清零，惯量有效性/标定标志保持。 */
	target[0] = 1024; target[1] = -1024; target[2] = 1024;
	RateTorque_Update(&rt, target, gyro);
	RateTorque_ClearOutputs(&rt);
	want_alpha[0] = 0; want_alpha[1] = 0; want_alpha[2] = 0;
	want_tau[0] = 0; want_tau[1] = 0; want_tau[2] = 0;
	if (check_alpha(&rt, want_alpha, "clear alpha")) return 1;
	if (check_tau(&rt, want_tau, "clear tau")) return 1;
	if (rt.inertia_valid != EXPECT_INERTIA_VALID) {
		printf("FAIL clear changed inertia_valid\n");
		return 1;
	}

	printf("PASS rate torque: inertia_valid=%u tau_calibrated=%u "
		   "alpha Q16, tau Q20; J=%d/%d/%d, hand tau=%d/%d/0\n",
		   rt.inertia_valid, rt.tau_calibrated,
		   MODEL_INERTIA_ROLL_Q20, MODEL_INERTIA_PITCH_Q20,
		   MODEL_INERTIA_YAW_Q20,
		   (int)tau_hand[0], (int)tau_hand[1]);
	return 0;
}
