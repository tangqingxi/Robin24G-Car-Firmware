/*
 * 手动给定模块回归。
 *
 * 主机侧用 double 计算参考结果，对比 两种模式的角度给定；正式固件路径仍只使用有界 32 位定点。
 *
 * 输入单位与编码：
 *   - 油门/横滚/俯仰/偏航杆量：原始计数，范围 ±MOTOR_STICK_MAX（±307）；
 *   - 俯仰杆正向对应机头向下，横滚杆正向对应右倾；
 *   - 航向 yaw_deg100：0.01° 计数，40.00° -> 4000；
 *   - 高度 h、垂速 v：1 m 或 1 m/s 编码为 65536；
 *   - 目标推力 T_d：1 N 编码为 65536；
 *   - 目标角度每计数为 π/18000 rad。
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

#define TEST_VZ_UP_Q16 	((s32)lround(FLIGHT_ALT_VZ_UP_MPS * 65536.0))
#define TEST_VZ_DOWN_Q16 	((s32)lround(FLIGHT_ALT_VZ_DOWN_MPS * 65536.0))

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

/* 与定点实现独立：把横滚/俯仰杆量按圆盘限幅，返回归一化后的方向和幅值。 */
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

static int max_err;

static void check_angles(const ManualSetpointOutput *out, int roll, int pitch)
{
	double sr, sp;
	int a, b;
	limit_stick(roll, pitch, &sr, &sp);
	a = abs(out->roll_deg100 - (int)lround(sr * FLIGHT_MAX_TILT_DEG * 100));
	b = abs(out->pitch_deg100 + (int)lround(sp * FLIGHT_MAX_TILT_DEG * 100));
	if (a > max_err) max_err = a;
	if (b > max_err) max_err = b;
	if (a > 1 || b > 1) fail("angle mapping");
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
	if (!out.valid || out.roll_deg100 || out.pitch_deg100 || out.T_d_q16 != MotorMixer_ManualThrustQ16(0))
		fail("zero stick stabilized");
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 0, 0, 0, &out);
	if (out.roll_deg100 != 0 || out.pitch_deg100 != 0 || out.vz_d_q16 != 0)
		fail("zero stick altitude");

	// 2. 横滚/俯仰单轴正负满杆与双满杆，和 double 参考比较；
	//    双满杆需先按圆盘限幅，防止合成倾角超过最大倾角。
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
			check_angles(&out, cmd[3], cmd[2]);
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
			check_angles(&out, cmd[3], cmd[2]);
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

	// 4. 偏航打杆跟随估计航向并给满偏航角速度；回中后锁存当前航向，
	//    估计航向漂移不覆盖锁存值，再打杆才解除。
	cmd[0] = 0; cmd[1] = MOTOR_STICK_MAX;
	run(&s, FLIGHT_MODE_STABILIZED, cmd, 1, &yaw40, 1, 0, 0, 0, &out);
	if (out.yaw_lock_valid || abs(out.yaw_deg100 - 4000) > 30
		|| out.yaw_rate_d_q10 != (s32)lround(FLIGHT_YAW_RATE_MAX_RAD_S * 1024.0))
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
	//    期望方向按杆量在机体系分解，再旋转到 NED 北/东。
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
			check_angles(&out, cmd[3], cmd[2]);
		}
		for (int k = 0; k < 2; k++) {
			ManualSetpointState sa;
			euler_q_t yq = q_from_euler(k ? -179 : 179);

			ManualSetpoint_Init(&sa);
			cmd[3] = 0; cmd[2] = MOTOR_STICK_MAX;
			run(&sa, FLIGHT_MODE_ALTITUDE, cmd, 1, &yq, 1,
				0, 0, 0, &out);
			check_angles(&out, cmd[3], cmd[2]);
		}
	}

	// 6. Altitude 正常杆量：先回中完成 K3 入口锁高，再测试升降符号。
	//    上升杆给负垂速（NED 向上），下降杆给正垂速；死区内给零。
	ManualSetpoint_Init(&s);
	cmd[0] = 0; cmd[2] = 0; cmd[3] = 0;
	run(&s, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1, 0, 0, 1, &out);
	if (!out.z_ref_valid) fail("altitude center entry lock");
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

	// 7. K3 切入 Altitude 立即锁高：上升/下降都锁当前高度，不等垂速。
	for (int k = 0; k < 2; k++) {
		ManualSetpointState sk;

		ManualSetpoint_Init(&sk);
		cmd[0] = 0; cmd[2] = 0; cmd[3] = 0;
		run(&sk, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			65536, k ? -32768 : 32768, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -65536
			|| out.vz_d_q16 != 0)
			fail("K3 immediate hold");
	}

	// 最小有符号高度不能取反：首次切入不锁存，恢复可表示高度后重锁。
	{
		ManualSetpointState sn;

		ManualSetpoint_Init(&sn);
		cmd[0] = 0;
		run(&sn, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			(s32)0x80000000, 0, 1, &out);
		if (!out.valid || out.z_ref_valid)
			fail("min height entry should not lock");
		run(&sn, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			65536, 0, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -65536)
			fail("min height entry recovery");
	}

	// 正常回中重锁时也要检查最小有符号高度。
	{
		ManualSetpointState sr;

		ManualSetpoint_Init(&sr);
		cmd[0] = 0;
		run(&sr, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			65536, 0, 1, &out);
		cmd[0] = 100;
		run(&sr, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			65536, 0, 1, &out);
		if (out.z_ref_valid) fail("min height preclear hold");
		cmd[0] = 0;
		run(&sr, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			(s32)0x80000000, 0, 1, &out);
		if (out.z_ref_valid) fail("min height re-center should not lock");
		run(&sr, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			131072, 0, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -131072)
			fail("min height re-center recovery");
	}

	// 离中切入：立即锁高；第一次回中只清保护，不重锁；再次离中后
	// 回中立即锁到新高度。
	{
		ManualSetpointState sp;

		ManualSetpoint_Init(&sp);
		cmd[0] = 100; cmd[2] = 0; cmd[3] = 0;
		run(&sp, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			65536, 32768, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -65536
			|| out.vz_d_q16 != 0)
			fail("off-center K3 entry does not hold");
		// 下一拍高度变化，参考必须保持。
		run(&sp, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			131072, 32768, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -65536)
			fail("K3 hold overwritten");
		// 第一次回中：只解除切入保护，仍保持 K3 高度。
		cmd[0] = 0;
		run(&sp, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			131072, 32768, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -65536)
			fail("first center relocked");
		// 持续回中也不重锁。
		run(&sp, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			196608, 32768, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -65536)
			fail("center hold overwritten");
		// 再次离中进入杆量控垂速，回中当拍立即锁新高度。
		cmd[0] = 100;
		run(&sp, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			196608, 0, 1, &out);
		if (out.z_ref_valid) fail("off-center hold not cleared");
		cmd[0] = 0;
		run(&sp, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			262144, 0, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -262144
			|| out.vz_d_q16 != 0)
			fail("normal re-center did not lock new height");
	}

	// 9. 垂向估计无效时 K3 仍可切到 Altitude，但不能伪造高度锁存；
	//    首个有效垂直样本到来后才锁高。
	{
		ManualSetpointState sv;

		ManualSetpoint_Init(&sv);
		cmd[0] = 0; cmd[2] = 0; cmd[3] = 0;
		run(&sv, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			65536, 0, 0, &out);
		if (!out.valid || out.z_ref_valid)
			fail("invalid vertical should wait");
		run(&sv, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			131072, 0, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -131072)
			fail("vertical recovery did not lock");
	}

	// 8. 退出 Altitude 清除旧锁高，防止下次进入沿用过期高度；
	//    再进入时按当前高度重新锁存。
	{
		ManualSetpointState se;

		ManualSetpoint_Init(&se);
		cmd[0] = 0; cmd[2] = 0; cmd[3] = 0;
		run(&se, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			65536, 0, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -65536)
			fail("exit test initial hold");
		run(&se, FLIGHT_MODE_STABILIZED, cmd, 1, &level, 1,
			65536, 0, 1, &out);
		if (out.z_ref_valid) fail("exit did not clear hold");
		run(&se, FLIGHT_MODE_ALTITUDE, cmd, 1, &level, 1,
			131072, 0, 1, &out);
		if (!out.z_ref_valid || out.z_ref_q16 != -131072)
			fail("re-enter did not relock");
	}

	// 9. 模式切换重建立航向；输入失效清空输出，恢复后重新锁存。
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
		   "max_err=%d (deg100)\n", max_err);
	return 0;
}
