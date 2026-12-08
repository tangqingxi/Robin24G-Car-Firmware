/*
 * 带桨姿态 Kp 台架固件回归（真实 FlightLoop 入口）。
 *
 * 覆盖：
 *   1. 上电 PWM 为零，高油门不能解锁，低杆才能解锁；
 *   2. 解锁后手动油门映射成四路相同 PWM；
 *   3. 姿态目标和 K3 不参与台架电机输出；
 *   4. 上锁、急停和失联后四路清零；
 *   5. ATTK v3 帧回传四路实际 PWM 和解锁状态。
 * 所有注释使用中文。
 */
#include "test_bench_common.h"

#if !C_ATT_KP_BENCH || !C_ATT_KP_MOTOR_ON
#error "本回归必须用 -DC_ATT_KP_BENCH=1 -DC_ATT_KP_MOTOR_ON=1 构建"
#endif

static u16 frame_u16(int off)
{
	return (u16)(g_last_attk[off] | ((u16)g_last_attk[off + 1] << 8));
}

static void check_pwm(int throttle, const char *what)
{
	u16 pwm[4];
	u16 want = (u16)MotorMixer_Thrust(throttle);

	get_pwm(pwm);
	check_equal(pwm, want, what);
}

int main(void)
{
	u16 pwm[4];

	FlightLoop_Init();
	step();

	// 上电无遥控：四路为零。
	get_pwm(pwm);
	check_equal(pwm, 0, "上电 pwm");
	if (get_pwm(pwm)) {
		fail("上电已解锁");
	}

	// 高油门不能解锁；释放按键后再用低杆解锁。
	rc_packet(100, FLIGHT_EVENT_UNLOCK);
	step();
	get_pwm(pwm);
	check_equal(pwm, 0, "高油门解锁");
	if (get_pwm(pwm)) {
		fail("高油门被错误解锁");
	}
	rc_packet(100, 0);
	step();
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	if (!get_pwm(pwm)) {
		fail("低杆未解锁");
	}
	check_pwm(-307, "低杆解锁 PWM");

	// 油门驱动四路相同输出。
	rc_packet(0, 0);
	step();
	check_pwm(0, "中位油门 PWM");
	rc_packet(100, 0);
	step();
	check_pwm(100, "高油门 PWM");

	// 姿态目标不改变台架输出。
	g_target[0] = 8192;
	g_target[1] = -8192;
	g_target[2] = 4096;
	rc_packet(100, 0);
	step();
	check_pwm(100, "姿态目标不影响 PWM");
	g_target[0] = 0;
	g_target[1] = 0;
	g_target[2] = 0;

	// 检查 ATTK v3 帧确实带上四路实际 PWM 和解锁状态。
	for (int i = 0; i < 12; i++) {
		rc_packet(100, 0);
		step();
	}
	if (g_last_attk_len != ATT_KP_BENCH_FRAME_LEN
		|| g_last_attk[3] != 0x03) {
		printf("FAIL ATTK v3 长度/版本=%u/0x%02X\n",
			   g_last_attk_len, g_last_attk[3]);
		return 1;
	}
	{
		u16 want = (u16)MotorMixer_Thrust(100);

		if (frame_u16(95) != want || frame_u16(97) != want
			|| frame_u16(99) != want || frame_u16(101) != want) {
			printf("FAIL ATTK v3 PWM=%u/%u/%u/%u want=%u\n",
				   frame_u16(95), frame_u16(97), frame_u16(99),
				   frame_u16(101), want);
			return 1;
		}
		if (g_last_attk[103] != 1) {
			fail("ATTK v3 未回传解锁状态");
		}
	}

	// 急停：四路清零。
	rc_packet(-307, FLIGHT_EVENT_ESTOP);
	step();
	get_pwm(pwm);
	check_equal(pwm, 0, "急停 pwm");
	if (get_pwm(pwm)) {
		fail("急停仍解锁");
	}

	// 重新低杆解锁后失联：四路清零。
	rc_packet(-307, 0);
	step();
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	if (!get_pwm(pwm)) {
		fail("急停后重新解锁失败");
	}
	for (int i = 0; i < 130; i++) {
		step();
	}
	get_pwm(pwm);
	check_equal(pwm, 0, "失联 pwm");
	if (get_pwm(pwm)) {
		fail("失联仍解锁");
	}

	printf("PASS attitude Kp motor-on: throttle=%u/%u/%u, "
		   "attitude ignored, lock/link zero, ATTK v3 pwm\n",
		   MotorMixer_Thrust(-307), MotorMixer_Thrust(0),
		   MotorMixer_Thrust(100));
	return 0;
}
