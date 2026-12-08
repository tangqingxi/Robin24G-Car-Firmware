/*
 * 角速度 P 环 → 目标角加速度 → 目标力矩回归。
 *
 * 覆盖：
 *   1. 零误差；
 *   2. roll/pitch/yaw 独立 P = 30/18/19 s⁻¹ 的正负号；
 *   3. 不再有 ±32 rad/s² 的角加速度限幅；
 *   4. 模型惯量直接参与 τ 计算，覆盖惯量后 τ 随之变化；
 *   5. τ 定点舍入；
 *   6. 控制无效时清输出，惯量来源标志保留。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <string.h>

#include "FlightConfig.h"
#include "model.h"
#include "RateTorque.h"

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

/* τ_Q20 = round(J_Q20 × α_Q16 / 65536)，用于计算期望值。 */
static s32 round_tau(s32 j_q20, s32 alpha_q16)
{
	long long v = (long long)j_q20 * alpha_q16;
	long long half = 32768LL;

	if (v >= 0) {
		return (s32)((v + half) >> 16);
	}
	return (s32)-(((-v) + half) >> 16);
}

int main(void)
{
	RateTorque rt;
	int target[3];
	int gyro[3];
	s32 want_alpha[3];
	s32 want_tau[3];

	memset(&rt, 0, sizeof(rt));
	RateTorque_Init(&rt);
	if (rt.tau_calibrated != (MODEL_INERTIA_CALIBRATED ? 1u : 0u)) {
		printf("FAIL tau_calibrated=%u\n", rt.tau_calibrated);
		return 1;
	}

	/* 1. 零误差：α 和 τ 都为零。 */
	target[0] = 100; target[1] = -200; target[2] = 300;
	gyro[0] = 100; gyro[1] = -200; gyro[2] = 300;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = 0; want_alpha[1] = 0; want_alpha[2] = 0;
	want_tau[0] = 0; want_tau[1] = 0; want_tau[2] = 0;
	if (check_alpha(&rt, want_alpha, "zero alpha")) return 1;
	if (check_tau(&rt, want_tau, "zero tau")) return 1;

	/* 2. 正负号与独立 P：err=(1,-1,1) rad/s。
	 *    α = (30,-18,19) rad/s²，τ = J×α。 */
	target[0] = 1024; target[1] = -1024; target[2] = 1024;
	gyro[0] = 0; gyro[1] = 0; gyro[2] = 0;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = 30 * 65536;
	want_alpha[1] = -18 * 65536;
	want_alpha[2] = 19 * 65536;
	if (check_alpha(&rt, want_alpha, "sign alpha")) return 1;
	want_tau[0] = 30 * MODEL_INERTIA_ROLL_Q20;
	want_tau[1] = -18 * MODEL_INERTIA_PITCH_Q20;
	want_tau[2] = 19 * MODEL_INERTIA_YAW_Q20;
	if (check_tau(&rt, want_tau, "sign tau")) return 1;

	/* 3. 不再限幅：err=100 rad/s 时 α=(3000,-1800,1900) rad/s²。 */
	target[0] = 102400; target[1] = -102400; target[2] = 102400;
	gyro[0] = 0; gyro[1] = 0; gyro[2] = 0;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = 3000 * 65536;
	want_alpha[1] = -1800 * 65536;
	want_alpha[2] = 1900 * 65536;
	if (check_alpha(&rt, want_alpha, "no alpha limit")) return 1;
	want_tau[0] = 3000 * MODEL_INERTIA_ROLL_Q20;
	want_tau[1] = -1800 * MODEL_INERTIA_PITCH_Q20;
	want_tau[2] = 1900 * MODEL_INERTIA_YAW_Q20;
	if (check_tau(&rt, want_tau, "large tau")) return 1;

	/* 4. τ 定点舍入：err=6 Q10 → α=11520 Q16，
	 *    默认 J=37 时 τ=37×11520/65536=6.50 → 7。 */
	target[0] = 6; target[1] = 0; target[2] = 0;
	gyro[0] = 0; gyro[1] = 0; gyro[2] = 0;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = 11520;
	want_alpha[1] = 0;
	want_alpha[2] = 0;
	if (check_alpha(&rt, want_alpha, "round alpha")) return 1;
	want_tau[0] = round_tau(MODEL_INERTIA_ROLL_Q20, 11520);
	want_tau[1] = 0;
	want_tau[2] = 0;
	if (check_tau(&rt, want_tau, "round tau")) return 1;

	target[0] = -6;
	RateTorque_Update(&rt, target, gyro);
	want_alpha[0] = -11520;
	want_tau[0] = -round_tau(MODEL_INERTIA_ROLL_Q20, 11520);
	if (check_alpha(&rt, want_alpha, "round alpha neg")) return 1;
	if (check_tau(&rt, want_tau, "round tau neg")) return 1;

	/* 5. 控制无效清理：α/τ 清零，来源标志保持。 */
	target[0] = 1024; target[1] = -1024; target[2] = 1024;
	RateTorque_Update(&rt, target, gyro);
	RateTorque_ClearOutputs(&rt);
	want_alpha[0] = 0; want_alpha[1] = 0; want_alpha[2] = 0;
	want_tau[0] = 0; want_tau[1] = 0; want_tau[2] = 0;
	if (check_alpha(&rt, want_alpha, "clear alpha")) return 1;
	if (check_tau(&rt, want_tau, "clear tau")) return 1;
	if (rt.tau_calibrated != (MODEL_INERTIA_CALIBRATED ? 1u : 0u)) {
		printf("FAIL clear changed tau_calibrated\n");
		return 1;
	}

	printf("PASS rate torque: J=%d/%d/%d Q20, Kp=30/18/19, "
		   "tau=%d/%d/%d Q20 at 1 rad/s error\n",
		   MODEL_INERTIA_ROLL_Q20, MODEL_INERTIA_PITCH_Q20,
		   MODEL_INERTIA_YAW_Q20,
		   30 * MODEL_INERTIA_ROLL_Q20,
		   -18 * MODEL_INERTIA_PITCH_Q20,
		   19 * MODEL_INERTIA_YAW_Q20);
	return 0;
}
