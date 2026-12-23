/*
 * McRateControl 主机回归。
 *
 * 角速度误差经 P/I/D 与模型惯量换算为三轴力矩，输出单位为 N·m。
 * 覆盖：
 *   - 默认 I=D=0 时三轴 P 的力矩大小、方向和符号；
 *   - 以 -DMC_RATE_KI_* 启用积分时，实际 dt、跨拍累加、未解锁/恢复/
 *     切模式/无新样本/输入无效时清积分；
 *   - 以 -DMC_RATE_KD_* 启用微分时，首拍 D=0、次拍按实测角速度差分、
 *     断采恢复首拍 D=0；
 *   - dt=0 和超过 1.28 s 窗口的样本必须判无效并清历史。
 *
 * 主机整数与物理量换算（只在本文件使用）：
 *   - 角速度 1 rad/s 编码为 1024，例如 100 -> 0.09765625 rad/s；
 *   - 惯量和力矩均按 1/1048576 N·m 计数，例如 37 -> 3.53e-5 kg·m²；
 *   - 时间 dt 由系统 tick 数除以 CLOCK_SYS_CLOCK_HZ 得到秒，例如
 *     96000 tick @ 24 MHz = 4 ms。
 * 主机参考使用 double；正式路径只有整数定点。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "McRateControl.h"
#include "McControlTuning.h"
#include "FlightConfig.h"
#include "FlightTuning.h"
#include "model.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	exit(1);
}

static int near_i(s32 a, s32 b, s32 tol)
{
	s32 d = a - b;

	return d <= tol && d >= -tol;
}

static double j_axis(int i)
{
	const double j_q20[3] = {
		MODEL_INERTIA_ROLL_Q20, MODEL_INERTIA_PITCH_Q20,
		MODEL_INERTIA_YAW_Q20
	};

	// 模型惯量按 1/1048576 kg·m² 计数；例如 37 约等于 3.53e-5 kg·m²。
	return j_q20[i] / 1048576.0;
}

static void run(McRateControlState *s, u8 mode, u8 armed,
				const s32 wd[3], u8 wv, const s32 g[3],
				u32 dt, u8 new_sample, McRateControlOutput *out)
{
	McRateControl_Update(s, mode, armed, 1, wd, wv, g, dt, new_sample, out);
}

static void __attribute__((unused))
check_zero(const McRateControlOutput *out, const char *what)
{
	if (out->valid || out->tau_q20[0] || out->tau_q20[1]
		|| out->tau_q20[2]) {
		printf("FAIL %s tau=%d/%d/%d valid=%d\n", what,
			   out->tau_q20[0], out->tau_q20[1], out->tau_q20[2],
			   out->valid);
		exit(1);
	}
}

int main(void)
{
	const s32 kp_q16[3] = {
		MC_RATE_KP_ROLL_Q16, MC_RATE_KP_PITCH_Q16, MC_RATE_KP_YAW_Q16
	};
	McRateControlState s;
	McRateControlOutput out;
	s32 wd[3] = { 0, 0, 0 }, gyro[3] = { 0, 0, 0 };

	// 1. 默认 I/D=0：三轴 P 输出，经模型惯量换算成力矩，单位 N·m。
	McRateControl_Init(&s);
	wd[0] = 1024;   // 1 rad/s
	wd[1] = -1024;
	wd[2] = 2048;   // 2 rad/s
	run(&s, 1, 1, wd, 1, gyro, 120000u, 1, &out);
	if (!out.valid) fail("default P valid");
	for (int i = 0; i < 3; i++) {
		double alpha = kp_q16[i] / 65536.0 * (wd[i] / 1024.0);
		double tau = j_axis(i) * alpha * 1048576.0;
		s32 want = (s32)lround(tau);

		if (!near_i(out.tau_q20[i], want, 3)) {
			printf("FAIL P axis%d tau=%d want=%d\n", i,
				   out.tau_q20[i], want);
			fail("P torque");
		}
	}
	if (out.tau_q20[0] <= 0 || out.tau_q20[1] >= 0
		|| out.tau_q20[2] <= 0) {
		fail("P direction");
	}

#if MC_RATE_KI_ROLL_Q16 != 0
	// 2. 积分余数：Ki=1.0、误差 0.0488 rad/s、周期 5 ms。
	//    每拍增量 0.25 个积分整数单位，400 拍后应为 0.09766 rad。
	McRateControl_Init(&s);
	memset(wd, 0, sizeof(wd));
	memset(gyro, 0, sizeof(gyro));
	wd[0] = 50;  // 50/1024 ≈ 0.0488 rad/s
	for (int k = 0; k < 400; k++) {
		run(&s, 1, 1, wd, 1, gyro, 120000u, 1, &out);
		if (!out.valid) fail("I positive valid");
		if (k == 0 && (s.i_q10[0] != 0 || s.i_rem[0] != 6000000))
			fail("I first sub-unit");
		if (k == 3 && (s.i_q10[0] != 1 || s.i_rem[0] != 0))
			fail("I four-tick carry");
	}
	if (s.i_q10[0] != 100 || s.i_rem[0] != 0) {
		printf("FAIL I positive i=%d rem=%d\n", s.i_q10[0], s.i_rem[0]);
		fail("I 400 positive");
	}

	// 负误差应得到对称的负积分；首拍不预先扣减整数单位。
	McRateControl_Init(&s);
	wd[0] = -50;
	run(&s, 1, 1, wd, 1, gyro, 120000u, 1, &out);
	if (s.i_q10[0] != 0 || s.i_rem[0] != -6000000)
		fail("I negative first sub-unit");
	for (int k = 1; k < 400; k++) {
		run(&s, 1, 1, wd, 1, gyro, 120000u, 1, &out);
	}
	if (s.i_q10[0] != -100 || s.i_rem[0] != 0) {
		printf("FAIL I negative i=%d rem=%d\n", s.i_q10[0], s.i_rem[0]);
		fail("I 400 negative");
	}

	// 改变实际采样间隔为 4 ms：每拍 0.2 个单位，400 拍为 80。
	McRateControl_Init(&s);
	wd[0] = 50;
	for (int k = 0; k < 400; k++) {
		run(&s, 1, 1, wd, 1, gyro, 96000u, 1, &out);
	}
	if (s.i_q10[0] != 80 || s.i_rem[0] != 0) {
		printf("FAIL I dt change i=%d rem=%d\n", s.i_q10[0], s.i_rem[0]);
		fail("I actual dt");
	}

	// 清除历史后，余数也从零开始；5 拍才累积到 1 个整数单位。
	run(&s, 1, 0, wd, 1, gyro, 96000u, 1, &out);
	check_zero(&out, "unarmed");
	if (s.i_q10[0] != 0 || s.i_rem[0] != 0) fail("I reset state");
	for (int k = 0; k < 5; k++) {
		run(&s, 1, 1, wd, 1, gyro, 96000u, 1, &out);
	}
	if (s.i_q10[0] != 1 || s.i_rem[0] != 0)
		fail("I reset then accumulate");

	// 模式切换时先清历史，再按新模式下的一拍重新累积。
	run(&s, 0, 1, wd, 1, gyro, 96000u, 1, &out);
	if (s.i_q10[0] != 0 || s.i_rem[0] != 4800000)
		fail("I mode switch state");
	run(&s, 0, 1, wd, 1, gyro, 96000u, 0, &out);
	check_zero(&out, "no new sample");
	if (s.i_q10[0] != 0 || s.i_rem[0] != 0) fail("I no sample reset");
	run(&s, 0, 1, wd, 1, gyro, 96000u, 1, &out);
	run(&s, 0, 1, wd, 0, gyro, 96000u, 1, &out);
	check_zero(&out, "upstream invalid");
	if (s.i_q10[0] != 0 || s.i_rem[0] != 0) fail("I upstream reset");
	run(&s, 0, 1, wd, 1, gyro, 0u, 1, &out);
	check_zero(&out, "dt zero");
	run(&s, 0, 1, wd, 1, gyro,
		(u32)C_ATT_MAX_UPDATE_DT_100US * FLIGHT_TICKS_PER_100US + 1u,
		1, &out);
	check_zero(&out, "dt window");
#endif

#if MC_RATE_KD_ROLL_Q16 != 0
	// 3. 微分：首拍无历史，D 必须为 0；次拍按实测 gyro 与 dt 差分。
	McRateControl_Init(&s);
	memset(wd, 0, sizeof(wd));
	memset(gyro, 0, sizeof(gyro));
	run(&s, 1, 1, wd, 1, gyro, 96000u, 1, &out);
	if (!out.valid || out.tau_q20[0] != 0 || out.tau_q20[1] != 0
		|| out.tau_q20[2] != 0) {
		fail("D first tick zero");
	}
	gyro[0] = gyro[1] = gyro[2] = 100;  // 0.09765625 rad/s 角速度阶跃
	run(&s, 1, 1, wd, 1, gyro, 96000u, 1, &out);
	for (int i = 0; i < 3; i++) {
		double dt = 96000.0 / CLOCK_SYS_CLOCK_HZ;
		double e = -gyro[i] / 1024.0;
		double alpha = (kp_q16[i] / 65536.0) * e
					   - (MC_RATE_KD_ROLL_Q16 / 65536.0)
						 * (gyro[i] / 1024.0) / dt;
		s32 want = (s32)lround(j_axis(i) * alpha * 1048576.0);

		if (!near_i(out.tau_q20[i], want, 3)) {
			printf("FAIL D axis%d tau=%d want=%d\n", i,
				   out.tau_q20[i], want);
			fail("D derivative");
		}
	}
	run(&s, 1, 1, wd, 1, gyro, 96000u, 0, &out);
	check_zero(&out, "D no sample");
	run(&s, 1, 1, wd, 1, gyro, 96000u, 1, &out);
	for (int i = 0; i < 3; i++) {
		double e = -gyro[i] / 1024.0;
		double alpha = (kp_q16[i] / 65536.0) * e;
		s32 want = (s32)lround(j_axis(i) * alpha * 1048576.0);

		if (!near_i(out.tau_q20[i], want, 3))
			fail("D reset first tick");
	}
#endif

	// 解锁等待期间保留比例输出，清掉三轴积分及定点余数。
	{
		s32 demand[3] = {1024, 1024, 1024}, zero[3] = {0};
		McRateControl_Init(&s);
		s.last_mode = 1;
		for (int i = 0; i < 3; i++) s.i_q10[i] = s.i_rem[i] = 123;
		for (int n = 0; n < 100; n++) {
			McRateControl_Update(&s, 1, 1, 0, demand, 1, zero, 96000u, 1, &out);
			if (!out.valid || !out.tau_q20[0]) fail("startup P");
			for (int i = 0; i < 3; i++)
				if (s.i_q10[i] || s.i_rem[i]) fail("startup I");
		}
		run(&s, 1, 1, demand, 1, zero, 96000u, 1, &out);
		if (MC_RATE_KI_ROLL_Q16 && !s.i_q10[0]) fail("roll I");
		if (MC_RATE_KI_PITCH_Q16 && !s.i_q10[1]) fail("pitch I");
	}
	printf("PASS mc rate control: P torque/direction, I/D dt/reset, "
		   "invalid windows\n");
	return 0;
}
