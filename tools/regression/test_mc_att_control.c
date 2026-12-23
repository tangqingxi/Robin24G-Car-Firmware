/*
 * McAttControl 主机回归。
 *
 * 姿态误差到目标角速度的 P 控制，覆盖：
 *   - q/q_d 整体变号等价；
 *   - 滚转/俯仰/偏航误差方向与幅值；
 *   - 倾斜姿态下世界竖直偏航前馈的机体投影；
 *   - 180° 误差时 q_e.w=0 的符号确定性；
 *   - 上游无效、姿态未更新或零四元数范数时三轴清零。
 *
 * 主机整数与物理量换算（只在本文件使用）：
 *   - 四元数 1.0 编码为 32768；
 *   - 角速度 1 rad/s 编码为 1024，例如目标 0.1 rad/s -> 102。
 *   - 姿态 P 增益 1/s 在生成头中按同一比例放大，主机换算回 1/s 后比较。
 * 主机参考使用 double；正式路径只有整数定点。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "McAttControl.h"
#include "McControlTuning.h"

#define TEST_PI 3.14159265358979323846
#define TEST_ONE_Q15 32768.0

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

static void quat_axis(s32 q[4], int axis, double angle)
{
	double s = sin(angle / 2.0), c = cos(angle / 2.0);

	q[0] = (s32)lround(c * TEST_ONE_Q15);
	q[1] = 0;
	q[2] = 0;
	q[3] = 0;
	q[axis] = (s32)lround(s * TEST_ONE_Q15);
}

static void neg_q(s32 q[4])
{
	for (int i = 0; i < 4; i++) q[i] = -q[i];
}

static void set_sp(AttitudeThrustSetpointOutput *sp, const s32 qd[4],
				   s32 yaw_ff)
{
	memset(sp, 0, sizeof(*sp));
	sp->valid = 1;
	for (int i = 0; i < 4; i++) sp->q_d[i] = qd[i];
	sp->T_d_q16 = 27057;
	sp->yaw_rate_ff_q10 = yaw_ff;
}

static void run(const s32 q[4], u8 qv, const AttitudeThrustSetpointOutput *sp,
				McAttControlOutput *out)
{
	McAttControl_Update(q, qv, sp, out);
}

static void check_axis(int axis, double angle, double k)
{
	s32 q[4], qd[4];
	AttitudeThrustSetpointOutput sp;
	McAttControlOutput out;
	double want = k * angle * 1024.0;

	quat_axis(q, 3, 0.0);
	quat_axis(qd, axis, angle);
	set_sp(&sp, qd, 0);
	run(q, 1, &sp, &out);
	if (!out.valid || !near_i(out.omega_d_q10[axis - 1],
							  (s32)lround(want), 3)) {
		printf("FAIL axis %d omega=%d want=%.1f\n", axis,
			   out.omega_d_q10[axis - 1], want);
		fail("single-axis P");
	}
	for (int i = 1; i <= 3; i++) {
		if (i != axis && abs(out.omega_d_q10[i - 1]) > 2) {
			printf("FAIL axis %d leak %d=%d\n", axis, i,
				   out.omega_d_q10[i - 1]);
			fail("axis isolation");
		}
	}
}

int main(void)
{
	const double k_roll = MC_ATT_KP_ROLL_Q16 / 65536.0;
	const double k_pitch = MC_ATT_KP_PITCH_Q16 / 65536.0;
	const double k_yaw = MC_ATT_KP_YAW_Q16 / 65536.0;
	s32 q[4], qd[4], qn[4];
	AttitudeThrustSetpointOutput sp;
	McAttControlOutput out, out2;

	// 1. 三个轴的误差方向与大小。
	check_axis(1, 0.1, k_roll);
	check_axis(2, 0.1, k_pitch);
	check_axis(3, 0.1, k_yaw);
	check_axis(1, -0.1, k_roll);
	check_axis(2, -0.1, k_pitch);
	check_axis(3, -0.1, k_yaw);

	// 2. 倾斜 30° 时，世界竖直偏航前馈投影到机体 Y/Z 轴。
	quat_axis(q, 1, 30.0 * TEST_PI / 180.0);
	memcpy(qd, q, sizeof(qd));
	set_sp(&sp, qd, 1024);  // 前馈 1 rad/s，绕 NED 向下轴
	run(q, 1, &sp, &out);
	if (!out.valid || !near_i(out.omega_d_q10[0], 0, 2)
		|| !near_i(out.omega_d_q10[1], 512, 3)
		|| !near_i(out.omega_d_q10[2], 887, 3)) {
		printf("FAIL tilt yaw ff=%d/%d/%d\n", out.omega_d_q10[0],
			   out.omega_d_q10[1], out.omega_d_q10[2]);
		fail("yaw feedforward projection");
	}

	// 3. q、q_d 整体变号等价。
	quat_axis(q, 1, 0.15);
	quat_axis(qd, 2, -0.08);
	set_sp(&sp, qd, 300);
	run(q, 1, &sp, &out);
	neg_q(q);
	run(q, 1, &sp, &out2);
	for (int i = 0; i < 3; i++) {
		if (out.omega_d_q10[i] != out2.omega_d_q10[i])
			fail("q sign invariance");
	}
	neg_q(q);
	neg_q(qd);
	set_sp(&sp, qd, 300);
	run(q, 1, &sp, &out2);
	for (int i = 0; i < 3; i++) {
		if (out.omega_d_q10[i] != out2.omega_d_q10[i])
			fail("q_d sign invariance");
	}

	// 4. 180° 误差时 q_e.w=0，符号不唯一；实现用第一个非零向量分量定符号，
	//    正反向应给出相同角速度，避免翻转时抖动。
	quat_axis(q, 3, 0.0);
	quat_axis(qd, 1, TEST_PI);
	set_sp(&sp, qd, 0);
	run(q, 1, &sp, &out);
	neg_q(qd);
	set_sp(&sp, qd, 0);
	run(q, 1, &sp, &out2);
	if (!out.valid || !out2.valid
		|| out.omega_d_q10[0] != out2.omega_d_q10[0]
		|| out.omega_d_q10[1] != out2.omega_d_q10[1]
		|| out.omega_d_q10[2] != out2.omega_d_q10[2]) {
		printf("FAIL 180deg sign %d/%d/%d vs %d/%d/%d\n",
			   out.omega_d_q10[0], out.omega_d_q10[1],
			   out.omega_d_q10[2], out2.omega_d_q10[0],
			   out2.omega_d_q10[1], out2.omega_d_q10[2]);
		fail("w=0 sign");
	}
	if (out.omega_d_q10[0] <= 0) fail("w=0 positive axis");

	// 5. 上游无效、姿态未更新、四元数零范数都必须判无效并清零，
	//    防止用旧姿态继续输出角速度给定。
	quat_axis(q, 3, 0.0);
	quat_axis(qd, 3, 0.0);
	set_sp(&sp, qd, 123);
	run(q, 0, &sp, &out);
	if (out.valid || out.omega_d_q10[0] || out.omega_d_q10[1]
		|| out.omega_d_q10[2]) {
		fail("q invalid");
	}
	sp.valid = 0;
	run(q, 1, &sp, &out);
	if (out.valid || out.omega_d_q10[0] || out.omega_d_q10[1]
		|| out.omega_d_q10[2]) {
		fail("sp invalid");
	}
	sp.valid = 1;
	memset(qn, 0, sizeof(qn));
	run(qn, 1, &sp, &out);
	if (out.valid) fail("q zero norm");
	memcpy(qn, q, sizeof(qn));
	memset(sp.q_d, 0, sizeof(sp.q_d));
	run(qn, 1, &sp, &out);
	if (out.valid) fail("qd zero norm");

	printf("PASS mc att control: sign axes yaw-projection invalid "
		   "K=%.6f/%.6f/%.6f 1/s\n", k_roll, k_pitch, k_yaw);
	return 0;
}
