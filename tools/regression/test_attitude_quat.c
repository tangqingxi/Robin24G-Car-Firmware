/*
 * 四元数姿态外环回归。
 *
 * 覆盖：
 *   1. 纯 roll / 纯 pitch 目标的对应轴目标角速度，以及横滚/俯仰独立 Kp；
 *   2. 偏航打杆用估计航向构造 q_yaw、正负前馈方向和不累积杆量；
 *   3. 回中锁存 56°、扰动到 61° 仍回 56°、再打杆解除锁定；
 *   4. 非零横滚/俯仰下世界竖直轴偏航前馈投影；
 *   5. q 与 -q 等价、±180° 跨界短路径；
 *   6. 零推力不建立新回中锁定、恢复推力后锁存，以及重新解锁。
 * 所有注释使用中文。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "AttitudeControl.h"
#include "FlightConfig.h"
#include "FlightTuning.h"
#include "MotorMixer.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static euler_q_t q_from_euler(double roll_deg, double pitch_deg,
							  double yaw_deg)
{
	euler_q_t q;
	double r = roll_deg * M_PI / 180.0;
	double p = pitch_deg * M_PI / 180.0;
	double y = yaw_deg * M_PI / 180.0;
	double cr = cos(r / 2.0), sr = sin(r / 2.0);
	double cp = cos(p / 2.0), sp = sin(p / 2.0);
	double cy = cos(y / 2.0), sy = sin(y / 2.0);

	memset(&q, 0, sizeof(q));
	q.q[0] = (s32)lround((cr * cp * cy + sr * sp * sy) * 32768.0);
	q.q[1] = (s32)lround((sr * cp * cy - cr * sp * sy) * 32768.0);
	q.q[2] = (s32)lround((cr * sp * cy + sr * cp * sy) * 32768.0);
	q.q[3] = (s32)lround((cr * cp * sy - sr * sp * cy) * 32768.0);
	q.ready = 1;
	return q;
}

static void sticks(AttitudeControl *ac, int yaw, int pitch, int roll)
{
	int cmd[4] = { 0, yaw, pitch, roll };

	AttitudeControl_OnStick(ac, cmd);
}

static void run(AttitudeControl *ac, const euler_q_t *att, s32 thrust,
				u8 armed)
{
	AttitudeControl_Update(ac, att, armed, thrust, FLIGHT_PERIOD_TICKS);
}

static int abs_i(int v) { return v < 0 ? -v : v; }

int main(void)
{
	AttitudeControl ac;
	euler_q_t level = q_from_euler(0, 0, 0);
	euler_q_t tilt = q_from_euler(30, 0, 0);
	int roll_target, pitch_target, yaw_target;
	int cross_pitch, cross_roll;
	int ff_x, ff_y, ff_z;

	// 纯 roll 目标：只改变 roll 轴目标角速度。
	AttitudeControl_Init(&ac);
	sticks(&ac, 0, 0, 100);
	run(&ac, &level, MOTOR_HOVER_THRUST_Q16, 1);
	roll_target = ac.tgt_rate[0];
	cross_pitch = ac.tgt_rate[1];
	yaw_target = ac.tgt_rate[2];
	if (roll_target == 0 || cross_pitch != 0 || yaw_target != 0) {
		printf("FAIL pure roll rate=%d/%d/%d\n", roll_target,
			   cross_pitch, yaw_target);
		return 1;
	}
	if (roll_target != ((2 * ac.q_err[1]) * FLIGHT_ATT_KP_ROLL_Q8) >> 13) {
		fail("roll 外环 Kp 没有作用到 roll 轴");
	}

	// 纯 pitch 目标：只改变 pitch 轴目标角速度。
	AttitudeControl_Init(&ac);
	sticks(&ac, 0, 100, 0);
	run(&ac, &level, MOTOR_HOVER_THRUST_Q16, 1);
	pitch_target = ac.tgt_rate[1];
	cross_roll = ac.tgt_rate[0];
	if (pitch_target == 0 || cross_roll != 0 || ac.tgt_rate[2] != 0) {
		printf("FAIL pure pitch rate=%d/%d/%d\n", ac.tgt_rate[0],
			   pitch_target, ac.tgt_rate[2]);
		return 1;
	}
	if (pitch_target != ((2 * ac.q_err[2]) * FLIGHT_ATT_KP_PITCH_Q8) >> 13) {
		fail("pitch 外环 Kp 没有作用到 pitch 轴");
	}

	// 水平偏航前馈：立即产生 Z 轴目标速度。
	AttitudeControl_Init(&ac);
	sticks(&ac, FLIGHT_STICK_MAX, 0, 0);
	run(&ac, &level, MOTOR_HOVER_THRUST_Q16, 1);
	if (ac.tgt_rate[0] != 0 || ac.tgt_rate[1] != 0
		|| abs_i(ac.tgt_rate[2] - FLIGHT_YAW_STICK_RATE_GAIN_Q10) > 100) {
		printf("FAIL level yaw ff rate=%d/%d/%d\n", ac.tgt_rate[0],
			   ac.tgt_rate[1], ac.tgt_rate[2]);
		return 1;
	}

	// 倾斜 30°：目标姿态与当前一致，只剩偏航前馈投影。
	AttitudeControl_Init(&ac);
	sticks(&ac, FLIGHT_STICK_MAX, 0, FLIGHT_STICK_MAX);
	AttitudeControl_Update(&ac, &tilt, 1, MOTOR_HOVER_THRUST_Q16,
						   FLIGHT_PERIOD_TICKS);
	{
		int q0 = tilt.q[0], q1 = tilt.q[1], q2 = tilt.q[2], q3 = tilt.q[3];
		int vx = ((q1 * q3) >> 14) - ((q0 * q2) >> 14);
		int vy = ((q0 * q1) >> 14) + ((q2 * q3) >> 14);
		int vz = 32768 - ((q1 * q1) >> 14) - ((q2 * q2) >> 14);

		ff_x = (FLIGHT_YAW_STICK_RATE_GAIN_Q10 * vx) >> 15;
		ff_y = (FLIGHT_YAW_STICK_RATE_GAIN_Q10 * vy) >> 15;
		ff_z = (FLIGHT_YAW_STICK_RATE_GAIN_Q10 * vz) >> 15;
	}
	// q_des 与当前姿态的 Q15 量化误差会给一点外环修正，容许几个 LSB。
	if (abs_i(ac.tgt_rate[0] - ff_x) > 250
		|| abs_i(ac.tgt_rate[1] - ff_y) > 250
		|| abs_i(ac.tgt_rate[2] - ff_z) > 250) {
		printf("FAIL tilt ff rate=%d/%d/%d want=%d/%d/%d\n",
			   ac.tgt_rate[0], ac.tgt_rate[1], ac.tgt_rate[2],
			   ff_x, ff_y, ff_z);
		return 1;
	}

	// 回中：前馈归零。
	AttitudeControl_Init(&ac);
	sticks(&ac, 0, 0, 0);
	run(&ac, &level, MOTOR_HOVER_THRUST_Q16, 1);
	if (ac.tgt_rate[2] != 0) fail("yaw center ff not zero");

	// q 与 -q 等价。
	{
		AttitudeControl a, b;
		euler_q_t neg = level;

		neg.q[1] = -neg.q[1];
		neg.q[2] = -neg.q[2];
		neg.q[3] = -neg.q[3];
		AttitudeControl_Init(&a);
		AttitudeControl_Init(&b);
		sticks(&a, 100, 50, -30);
		sticks(&b, 100, 50, -30);
		run(&a, &level, MOTOR_HOVER_THRUST_Q16, 1);
		run(&b, &neg, MOTOR_HOVER_THRUST_Q16, 1);
		if (a.tgt_rate[0] != b.tgt_rate[0]
			|| a.tgt_rate[1] != b.tgt_rate[1]
			|| a.tgt_rate[2] != b.tgt_rate[2]) {
			fail("q 和 -q 控制输出不同");
		}
	}

	// ±180° 跨界：2° 差不应变成 358° 的大目标。
	{
		AttitudeControl a;
		euler_q_t y179 = q_from_euler(0, 0, 179);
		euler_q_t ym179 = q_from_euler(0, 0, -179);

		AttitudeControl_Init(&a);
		sticks(&a, 0, 0, 0);
		run(&a, &y179, MOTOR_HOVER_THRUST_Q16, 1);
		run(&a, &ym179, MOTOR_HOVER_THRUST_Q16, 1);
		if (abs_i(a.tgt_rate[2]) > 500) {
			printf("FAIL ±180 wrap yaw rate=%d\n", a.tgt_rate[2]);
			return 1;
		}
	}

	// 打杆：每拍用估计航向构造 q_yaw，不积分杆量；正负前馈方向正确。
	{
		AttitudeControl a, b;
		euler_q_t y40 = q_from_euler(0, 0, 40);

		AttitudeControl_Init(&a);
		sticks(&a, 1, 0, 0);
		for (int i = 0; i < 200; i++) {
			run(&a, &y40, MOTOR_HOVER_THRUST_Q16, 1);
		}
		if (abs_i(a.yaw_deg100 - 4000) > 20 || a.yaw_lock_valid
			|| a.tgt_rate[2] <= 0) {
			printf("FAIL yaw stick+ heading=%d ff=%d lock=%d\n",
				   a.yaw_deg100, a.tgt_rate[2], a.yaw_lock_valid);
			return 1;
		}
		{
			euler_q_t qlog = q_from_euler(0, 0, a.yaw_deg100 / 100.0);

			for (int i = 0; i < 4; i++) {
				if (abs_i(a.q_yaw[i] - qlog.q[i]) > 4
					|| abs_i(a.q_des[i] - qlog.q[i]) > 4) {
					printf("FAIL stick q/log mismatch i=%d\n", i);
					return 1;
				}
			}
		}

		AttitudeControl_Init(&b);
		sticks(&b, -1, 0, 0);
		for (int i = 0; i < 200; i++) {
			run(&b, &y40, MOTOR_HOVER_THRUST_Q16, 1);
		}
		if (abs_i(b.yaw_deg100 - 4000) > 20 || b.yaw_lock_valid
			|| b.tgt_rate[2] >= 0) {
			printf("FAIL yaw stick- heading=%d ff=%d lock=%d\n",
				   b.yaw_deg100, b.tgt_rate[2], b.yaw_lock_valid);
			return 1;
		}
	}

	// 回中锁存：打杆期间航向 40→56，回中当拍锁 56；下一拍扰动到 61
	// 仍以 56 为目标，纠偏方向指向 56。再打杆解除锁定。
	{
		AttitudeControl a;
		euler_q_t y40 = q_from_euler(0, 0, 40);
		euler_q_t y56 = q_from_euler(0, 0, 56);
		euler_q_t y61 = q_from_euler(0, 0, 61);

		AttitudeControl_Init(&a);
		sticks(&a, FLIGHT_STICK_MAX, 0, 0);
		run(&a, &y40, MOTOR_HOVER_THRUST_Q16, 1);
		run(&a, &y56, MOTOR_HOVER_THRUST_Q16, 1);
		if (abs_i(a.yaw_deg100 - 5600) > 20 || a.yaw_lock_valid)
			fail("打杆未跟随估计航向");

		sticks(&a, 0, 0, 0);
		run(&a, &y56, MOTOR_HOVER_THRUST_Q16, 1);
		if (!a.yaw_lock_valid || abs_i(a.yaw_deg100 - 5600) > 20)
			fail("回中未锁存 56°");

		run(&a, &y61, MOTOR_HOVER_THRUST_Q16, 1);
		if (!a.yaw_lock_valid || abs_i(a.yaw_deg100 - 5600) > 20
			|| a.tgt_rate[2] >= 0) {
			printf("FAIL yaw hold heading=%d rate=%d lock=%d\n",
				   a.yaw_deg100, a.tgt_rate[2], a.yaw_lock_valid);
			return 1;
		}

		sticks(&a, 1, 0, 0);
		run(&a, &y61, MOTOR_HOVER_THRUST_Q16, 1);
		if (a.yaw_lock_valid || abs_i(a.yaw_deg100 - 6100) > 20)
			fail("再打杆未解除锁定");
	}

	// 非零横滚下偏航前馈仍按世界竖直轴投影，而不是机体 Z 轴。
	{
		AttitudeControl a;
		euler_q_t tilt_pr = q_from_euler(25, -15, 0);
		int q0 = tilt_pr.q[0], q1 = tilt_pr.q[1];
		int q2 = tilt_pr.q[2], q3 = tilt_pr.q[3];
		int vx = ((q1 * q3) >> 14) - ((q0 * q2) >> 14);
		int vy = ((q0 * q1) >> 14) + ((q2 * q3) >> 14);
		int vz = 32768 - ((q1 * q1) >> 14) - ((q2 * q2) >> 14);
		int wx = (FLIGHT_YAW_STICK_RATE_GAIN_Q10 * vx) >> 15;
		int wy = (FLIGHT_YAW_STICK_RATE_GAIN_Q10 * vy) >> 15;
		int wz = (FLIGHT_YAW_STICK_RATE_GAIN_Q10 * vz) >> 15;

		AttitudeControl_Init(&a);
		// 横滚 25°、俯仰 −15°，杆量按同一映射给到对应目标；
		// 只剩世界竖直轴偏航前馈及其机体系投影。
		sticks(&a, FLIGHT_STICK_MAX, 154, 256);
		run(&a, &tilt_pr, MOTOR_HOVER_THRUST_Q16, 1);
		if (abs_i(a.tgt_rate[0] - wx) > 250
			|| abs_i(a.tgt_rate[1] - wy) > 250
			|| abs_i(a.tgt_rate[2] - wz) > 250) {
			printf("FAIL tilt yaw ff=%d/%d/%d want=%d/%d/%d\n",
				   a.tgt_rate[0], a.tgt_rate[1], a.tgt_rate[2],
				   wx, wy, wz);
			return 1;
		}
	}

	// 零推力不建立新的回中锁定；恢复正推力后锁存恢复时估计航向。
	{
		AttitudeControl a;
		euler_q_t y40 = q_from_euler(0, 0, 40);
		euler_q_t y50 = q_from_euler(0, 0, 50);
		euler_q_t y80 = q_from_euler(0, 0, 80);

		AttitudeControl_Init(&a);
		sticks(&a, FLIGHT_STICK_MAX, 0, 0);
		run(&a, &y40, MOTOR_HOVER_THRUST_Q16, 1);
		sticks(&a, 0, 0, 0);
		run(&a, &y40, 0, 1);
		if (a.yaw_lock_valid || !a.yaw_hold_pending)
			fail("零推力建立了回中锁定");
		for (int i = 0; i < 10; i++) {
			run(&a, &y50, 0, 1);
		}
		if (abs_i(a.yaw_deg100 - 4000) > 20 || !a.yaw_hold_pending)
			fail("零推力回中未保持航向");
		run(&a, &y50, MOTOR_HOVER_THRUST_Q16, 1);
		if (!a.yaw_lock_valid || a.yaw_hold_pending
			|| abs_i(a.yaw_deg100 - 5000) > 20)
			fail("恢复推力未锁存当时估计航向");
		run(&a, &y80, MOTOR_HOVER_THRUST_Q16, 1);
		if (abs_i(a.yaw_deg100 - 5000) > 20 || a.tgt_rate[2] >= 0)
			fail("锁定后被扰动仍应回 50°");

		AttitudeControl_Inhibit(&a);
		sticks(&a, 0, 0, 0);
		run(&a, &y80, MOTOR_HOVER_THRUST_Q16, 1);
		if (!a.yaw_lock_valid || abs_i(a.yaw_deg100 - 8000) > 20)
			fail("重新解锁未从当前估计航向建立锁定");
	}

	printf("PASS yaw stick: q_yaw=estimated heading, ±feedforward, no accumulation\n");
	printf("PASS yaw hold: 40->56 lock, 61 disturb -> 56 correction, re-stick release\n");
	printf("PASS yaw zero thrust: pending hold, resume locks current estimate\n");
	printf("PASS attitude quat: roll/pitch=%d/%d Kp=%d/%d yaw=%d, "
		   "tilt ff=%d/%d/%d\n",
		   roll_target, pitch_target, FLIGHT_ATT_KP_ROLL_Q8,
		   FLIGHT_ATT_KP_PITCH_Q8, FLIGHT_YAW_STICK_RATE_GAIN_Q10,
		   ff_x, ff_y, ff_z);
	return 0;
}
