/*
 * 手动给定模块回归。
 *
 * 主机侧用 double 计算参考结果，对比 Stabilized 倾斜四元数和 Altitude
 * 水平加速度；正式固件路径仍只使用有界 32 位定点。
 *
 * 覆盖：零杆、四路正负满杆、横滚俯仰双满杆、航向 ±180°、油门三点、
 * 升降符号、回中制动锁高、偏航锁定、模式切换和输入失效。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ManualSetpoint.h"
#include "FlightTuning.h"
#include "MotorMixer.h"

#define TEST_VZ_UP_Q16 	((s32)(((s32)FLIGHT_ALT_VZ_UP_MM_S * 65536 + 500) / 1000))
#define TEST_VZ_DOWN_Q16 	((s32)(((s32)FLIGHT_ALT_VZ_DOWN_MM_S * 65536 + 500) / 1000))

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	exit(1);
}

static euler_q_t q_from_euler(double yaw_deg)
{
	euler_q_t q;
	double y = yaw_deg * 3.14159265358979323846 / 180.0;
	double cy = cos(y / 2.0), sy = sin(y / 2.0);

	memset(&q, 0, sizeof(q));
	q.q[0] = (s32)lround(cy * 32768.0);
	q.q[3] = (s32)lround(sy * 32768.0);
	q.ready = 1;
	return q;
}

static void run(ManualSetpointState *s, u8 mode, const int cmd[4],
				u8 rc_valid, const euler_q_t *att, u8 att_valid,
				s32 h_q16, s32 v_up_q16, u8 vert_valid,
				ManualSetpointOutput *out)
{
	ManualSetpoint_Update(s, mode, cmd, rc_valid, att, att_valid,
						  h_q16, v_up_q16, vert_valid, out);
}

/* 与定点实现独立：double 参考的杆量归一化。 */
static double limit_stick(int roll, int pitch, double *sr, double *sp)
{
	double r = roll / (double)MOTOR_STICK_MAX;
	double p = pitch / (double)MOTOR_STICK_MAX;
	double m = hypot(r, p);

	if (m > 1.0) {
		r /= m;
		p /= m;
		m = 1.0;
	}
	*sr = r;
	*sp = p;
	return m;
}

static void expected_q(int roll, int pitch, double yaw_deg, double qe[4])
{
	double sr, sp, m = limit_stick(roll, pitch, &sr, &sp);
	double alpha = FLIGHT_MAX_TILT_DEG100 / 100.0 * 3.14159265358979323846
				   / 180.0;
	double theta = alpha * m;
	double ax = 0, ay = 0;
	double qy[4], qt[4];
	double y = yaw_deg * 3.14159265358979323846 / 180.0;

	if (m > 1e-9) {
		ax = sr / m;
		ay = -sp / m;
	}
	qt[0] = cos(theta / 2.0);
	qt[1] = ax * sin(theta / 2.0);
	qt[2] = ay * sin(theta / 2.0);
	qt[3] = 0;
	qy[0] = cos(y / 2.0); qy[1] = 0; qy[2] = 0; qy[3] = sin(y / 2.0);
	qe[0] = qy[0]*qt[0] - qy[1]*qt[1] - qy[2]*qt[2] - qy[3]*qt[3];
	qe[1] = qy[0]*qt[1] + qy[1]*qt[0] + qy[2]*qt[3] - qy[3]*qt[2];
	qe[2] = qy[0]*qt[2] - qy[1]*qt[3] + qy[2]*qt[0] + qy[3]*qt[1];
	qe[3] = qy[0]*qt[3] + qy[1]*qt[2] - qy[2]*qt[1] + qy[3]*qt[0];
}

static void expected_acc(int roll, int pitch, double yaw_deg,
						 double *an, double *ae)
{
	double sr, sp;
	double a = 9.80665 * tan(FLIGHT_MAX_TILT_DEG100 / 100.0
							 * 3.14159265358979323846 / 180.0);
	double y = yaw_deg * 3.14159265358979323846 / 180.0;
	double af, ar;

	(void)limit_stick(roll, pitch, &sr, &sp);
	af = a * sp;
	ar = a * sr;
	*an = (af * cos(y) - ar * sin(y)) * 65536.0;
	*ae = (af * sin(y) + ar * cos(y)) * 65536.0;
}

static int max_err;

static void check_q(const ManualSetpointOutput *out, int roll, int pitch)
{
	double qe[4];
	int e;

	expected_q(roll, pitch, out->yaw_deg100 / 100.0, qe);
	for (int i = 0; i < 4; i++) {
		e = abs(out->q_d[i] - (int)lround(qe[i] * 32768.0));
		if (e > max_err) max_err = e;
		if (e > 250) {
			printf("FAIL q[%d]=%d want=%.0f\n", i, out->q_d[i],
				   qe[i] * 32768.0);
			exit(1);
		}
	}
}

static void check_acc(const ManualSetpointOutput *out, int roll, int pitch)
{
	double an, ae;
	int e;

	expected_acc(roll, pitch, out->yaw_deg100 / 100.0, &an, &ae);
	e = abs(out->a_n_d_q16 - (int)lround(an));
	if (e > max_err) max_err = e;
	if (e > 3000) {
		printf("FAIL a_n=%d want=%.0f\n", out->a_n_d_q16, an);
		exit(1);
	}
	e = abs(out->a_e_d_q16 - (int)lround(ae));
	if (e > max_err) max_err = e;
	if (e > 3000) {
		printf("FAIL a_e=%d want=%.0f\n", out->a_e_d_q16, ae);
		exit(1);
	}
}

int main(void)
{
	ManualSetpointState s;
	ManualSetpointOutput out;
	euler_q_t level = q_from_euler(0);
	euler_q_t yaw40 = q_from_euler(40);
	euler_q_t yaw56 = q_from_euler(56);
	euler_q_t yaw61 = q_from_euler(61);
	int cmd[4] = { 0, 0, 0, 0 };

	ManualSetpoint_Init(&s);

	// 1. 零杆：Stabilized 单位四元数、中位推力；Altitude 水平加速度为零。
	run(&s, FLIGHT_MODE_STABILIZED, cmd, 1, &level, 1, 0, 0, 0, &out);
	if (!out.valid || out.q_d[0] != 32768 || out.q_d[1] || out.q_d[2]
		|| out.q_d[3] || out.T_d_q16 != MotorMixer_ManualThrustQ16(0))
		fail("zero stick stabilized");
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 0, 0, 0, &out);
	if (out.a_n_d_q16 != 0 || out.a_e_d_q16 != 0 || out.vz_d_q16 != 0)
		fail("zero stick altitude");

	// 2. 四路正负满杆与横滚俯仰双满杆，和 double 参考比较。
	{
		int cases[5][2] = {
			{ MOTOR_STICK_MAX, 0 }, { -MOTOR_STICK_MAX, 0 },
			{ 0, MOTOR_STICK_MAX }, { 0, -MOTOR_STICK_MAX },
			{ MOTOR_STICK_MAX, MOTOR_STICK_MAX }
		};

		ManualSetpoint_Init(&s);
		for (int i = 0; i < 5; i++) {
			cmd[3] = cases[i][0];
			cmd[2] = cases[i][1];
			run(&s, FLIGHT_MODE_STABILIZED, cmd, 1, &level, 1,
				0, 0, 0, &out);
			check_q(&out, cmd[3], cmd[2]);
		}
		// 航向 40° 和 ±179° 下仍按 q_yaw ⊗ q_tilt 合成。
		for (int k = 0; k < 3; k++) {
			ManualSetpointState sq;
			euler_q_t yq = k == 0 ? yaw40
							 : q_from_euler(k == 1 ? 179 : -179);

			ManualSetpoint_Init(&sq);
			cmd[3] = MOTOR_STICK_MAX;
			cmd[2] = -MOTOR_STICK_MAX;
			run(&sq, FLIGHT_MODE_STABILIZED, cmd, 1, &yq, 1,
				0, 0, 0, &out);
			check_q(&out, cmd[3], cmd[2]);
		}
	}

	// 3. Stabilized 油门低/中/高三点。
	cmd[2] = 0; cmd[3] = 0;
	for (int i = 0; i < 3; i++) {
		s32 want;

		cmd[0] = (i == 0) ? -MOTOR_STICK_MAX
				 : (i == 1) ? 0 : MOTOR_STICK_MAX;
		run(&s, FLIGHT_MODE_STABILIZED, cmd, 1, &level, 1, 0, 0, 0, &out);
		want = MotorMixer_ManualThrustQ16(cmd[0]);
		if (out.T_d_q16 != want) fail("stabilized throttle");
	}

	// 4. 偏航打杆跟估计航向，回中锁存，扰动不覆盖，再打杆解除。
	cmd[0] = 0; cmd[1] = MOTOR_STICK_MAX;
	run(&s, FLIGHT_MODE_STABILIZED, cmd, 1, &yaw40, 1, 0, 0, 0, &out);
	if (out.yaw_lock_valid || abs(out.yaw_deg100 - 4000) > 30
		|| out.yaw_rate_d_q10 != FLIGHT_YAW_STICK_RATE_GAIN_Q10)
		fail("yaw stick");
	cmd[1] = 0;
	run(&s, FLIGHT_MODE_STABILIZED, cmd, 1, &yaw56, 1, 0, 0, 0, &out);
	if (!out.yaw_lock_valid || abs(out.yaw_deg100 - 5600) > 30)
		fail("yaw center lock");
	run(&s, FLIGHT_MODE_STABILIZED, cmd, 1, &yaw61, 1, 0, 0, 0, &out);
	if (!out.yaw_lock_valid || abs(out.yaw_deg100 - 5600) > 30)
		fail("yaw lock overwritten");
	cmd[1] = MOTOR_STICK_MAX;
	run(&s, FLIGHT_MODE_STABILIZED, cmd, 1, &yaw61, 1, 0, 0, 0, &out);
	if (out.yaw_lock_valid || abs(out.yaw_deg100 - 6100) > 30)
		fail("yaw re-stick release");
	cmd[1] = 0;

	// 5. Altitude 水平加速度：零、前推、右滚、双满杆、航向 ±180°。
	{
		int cases[5][2] = {
			{ 0, 0 }, { MOTOR_STICK_MAX, 0 }, { 0, MOTOR_STICK_MAX },
			{ MOTOR_STICK_MAX, -MOTOR_STICK_MAX },
			{ MOTOR_STICK_MAX, MOTOR_STICK_MAX }
		};

		for (int i = 0; i < 5; i++) {
			ManualSetpointState sa;
			ManualSetpoint_Init(&sa);
			cmd[0] = 0; cmd[1] = 0;
			cmd[3] = cases[i][0];
			cmd[2] = cases[i][1];
			run(&sa, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
				0, 0, 0, &out);
			check_acc(&out, cmd[3], cmd[2]);
		}
		for (int k = 0; k < 2; k++) {
			ManualSetpointState sa;
			euler_q_t yq = q_from_euler(k ? -179 : 179);

			ManualSetpoint_Init(&sa);
			cmd[3] = 0; cmd[2] = MOTOR_STICK_MAX;
			run(&sa, FLIGHT_MODE_ALTITUDE, cmd, 1, &yq, 1,
				0, 0, 0, &out);
			check_acc(&out, cmd[3], cmd[2]);
		}
	}

	// 6. Altitude 升降符号和死区连续性。
	cmd[2] = 0; cmd[3] = 0;
	cmd[0] = MOTOR_STICK_MAX;
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 0, 0, 1, &out);
	if (!out.vz_valid || out.vz_d_q16 != -TEST_VZ_UP_Q16)
		fail("altitude up sign");
	cmd[0] = -MOTOR_STICK_MAX;
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 0, 0, 1, &out);
	if (!out.vz_valid || out.vz_d_q16 != TEST_VZ_DOWN_Q16)
		fail("altitude down sign");
	cmd[0] = FLIGHT_ALT_STICK_DEADBAND;
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 0, 0, 1, &out);
	if (out.vz_d_q16 != 0) fail("altitude deadband");
	cmd[0] = FLIGHT_ALT_STICK_DEADBAND + 1;
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 0, 0, 1, &out);
	if (out.vz_d_q16 >= 0) fail("altitude deadband edge");

	// 7. 回中制动：垂速大时不锁高；低速后锁存当拍高度并给零垂速。
	cmd[0] = 100;
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 65536, 13107, 1, &out);
	if (out.z_ref_valid) fail("altitude locked while moving");
	cmd[0] = 0;
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 65536, 13107, 1, &out);
	if (out.z_ref_valid || out.vz_d_q16 != 0) fail("altitude brake");
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 65536, 655, 1, &out);
	if (!out.z_ref_valid || out.z_ref_q16 != -65536 || out.vz_d_q16 != 0)
		fail("altitude lock after brake");
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 131072, 0, 1, &out);
	if (!out.z_ref_valid || out.z_ref_q16 != -65536)
		fail("altitude hold overwritten");
	cmd[0] = 100;
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 131072, 0, 1, &out);
	if (out.z_ref_valid) fail("altitude hold not cleared");

	// 8. 模式切换重建立航向；输入失效清空输出，恢复后重新锁存。
	cmd[0] = 0;
	run(&s, FLIGHT_MODE_STABILIZED, cmd, 1, &yaw40, 1, 0, 0, 0, &out);
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &yaw56, 1, 0, 0, 0, &out);
	if (!out.yaw_lock_valid || abs(out.yaw_deg100 - 5600) > 30)
		fail("mode switch yaw ref");
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 0, &yaw61, 1, 0, 0, 1, &out);
	if (out.valid || out.attitude_valid || out.z_ref_valid)
		fail("rc invalid output");
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &yaw61, 0, 0, 0, 1, &out);
	if (out.valid || out.attitude_valid) fail("att invalid output");
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &yaw61, 1, 0, 0, 1, &out);
	if (!out.valid || !out.yaw_lock_valid
		|| abs(out.yaw_deg100 - 6100) > 30)
		fail("revalid yaw ref");

	printf("PASS manual setpoint: tilt/throttle/yaw/altitude/invalid, "
		   "max_err=%d (Q15/Q16 LSB)\n", max_err);
	return 0;
}
