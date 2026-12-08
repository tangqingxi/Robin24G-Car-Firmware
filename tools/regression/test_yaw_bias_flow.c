/*
 * 偏航零偏测量固件全链回归（真实 FlightLoop 入口）。
 *
 * 覆盖：
 *   1. 开机等待解锁，未解锁不发非零 PWM；
 *   2. 低杆解锁自动执行 0 → 176 → 0 → 230 → 0 → 176 → 0；
 *   3. YBS 状态、步骤、稳定掩码和缺档掩码；
 *   4. UART 忙时控制继续，诊断帧只累计丢弃；
 *   5. 急停中途退出、重新解锁重跑、失联清零。
 * 所有注释使用中文。
 */
#include "test_bench_common.h"

#if !C_YAW_BIAS_BENCH
#error "本回归必须用 -DC_YAW_BIAS_BENCH=1 构建"
#endif

static void wait_done(void)
{
	int i;

	for (i = 0; i < 2000; i++) {
		if (YawBiasAllocBench_GetRunState() == YB_RUN_DONE) {
			return;
		}
		rc_packet(0, 0);
		step();
	}
	fail("偏航零偏自动档位未跑完");
}

static void check_ybs_state(long want_state, long want_missing)
{
	if (g_ybs_frames == 0) {
		fail("没有收到 YBS 帧");
	}
	if (ybs_field(19) != want_state) {
		printf("FAIL YBS run_state=%ld want=%ld\n",
			   ybs_field(19), want_state);
		exit(1);
	}
	if (ybs_field(21) != YB_SEQ_STEPS) {
		fail("YBS step_total");
	}
	if (ybs_field(23) != want_missing) {
		printf("FAIL YBS missing_mask=%ld want=%ld\n",
			   ybs_field(23), want_missing);
		exit(1);
	}
}

int main(void)
{
	u16 pwm[4];

	// 上电初始化并等一拍，机身固定、未解锁时只应发停桨数据。
	step();
	if (YawBiasAllocBench_GetRunState() != YB_RUN_WAIT) {
		fail("开机不是等待解锁");
	}
	run_keepalive(25);
	check_ybs_state(YB_RUN_WAIT, 0);
	get_pwm(pwm);
	check_equal(pwm, 0, "等待解锁 pwm");

	// 原有低杆解锁动作启动一轮自动档位。
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	if (YawBiasAllocBench_GetRunState() != YB_RUN_RUNNING
		|| YawBiasAllocBench_GetStep() != 0) {
		fail("解锁未启动自动档位");
	}
	get_pwm(pwm);
	check_equal(pwm, 0, "启动停桨 pwm");

	run_until_step(1, "176 档");
	get_pwm(pwm);
	check_equal(pwm, YB_YAW_PWM_LOW, "176 pwm");

	run_until_step(2, "176 后停桨");
	get_pwm(pwm);
	check_equal(pwm, 0, "176 后停桨 pwm");

	run_until_step(3, "230 档");
	get_pwm(pwm);
	check_equal(pwm, YB_YAW_PWM_HIGH, "230 pwm");

	run_until_step(4, "230 后停桨");
	get_pwm(pwm);
	check_equal(pwm, 0, "230 后停桨 pwm");

	run_until_step(5, "176 复测档");
	get_pwm(pwm);
	check_equal(pwm, YB_YAW_PWM_LOW, "复测 176 pwm");

	wait_done();
	get_pwm(pwm);
	check_equal(pwm, 0, "完成后停桨 pwm");
	if (YawBiasAllocBench_GetStepMask() != 0x7Fu) {
		printf("FAIL step_mask=0x%02X\n",
			   YawBiasAllocBench_GetStepMask());
		exit(1);
	}
	if (YawBiasAllocBench_GetMissingMask() != 0) {
		fail("完整一轮不应缺档");
	}
	run_keepalive(25);
	check_ybs_state(YB_RUN_DONE, 0);
	if (ybs_field(22) != 0x7F) {
		fail("YBS step_mask");
	}

	// UART 忙时控制继续，重新解锁后仍能跑 176 档。
	rc_packet(-307, FLIGHT_EVENT_ESTOP);
	step();
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	run_until_step(1, "UART 忙前 176 档");
	uart_send_end = 0;
	for (int i = 0; i < 30; i++) {
		rc_packet(0, 0);
		step();
	}
	get_pwm(pwm);
	check_equal(pwm, YB_YAW_PWM_LOW, "UART 忙时 176 pwm");
	if (!get_pwm(pwm)) {
		fail("UART 忙时被上锁");
	}
	uart_send_end = 1;
	if (YawBiasAllocBench_GetUartDrop() == 0) {
		fail("UART 忙未累计丢帧");
	}

	// 中途急停：本轮未跑完，缺档掩码必须非零。
	rc_packet(-307, FLIGHT_EVENT_ESTOP);
	step();
	get_pwm(pwm);
	check_equal(pwm, 0, "急停 pwm");
	if (YawBiasAllocBench_GetRunState() != YB_RUN_ABORT) {
		fail("急停未标记中断");
	}
	if (YawBiasAllocBench_GetMissingMask() == 0) {
		fail("中断轮不应缺档掩码为 0");
	}
	run_keepalive(25);
	check_ybs_state(YB_RUN_ABORT, ybs_field(23));
	if (ybs_field(23) == 0) {
		fail("YBS 中断缺档未上报");
	}

	// 重新解锁后失联：PWM 清零并标记中断。
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	run_until_step(1, "失联前 176 档");
	for (int i = 0; i < 130; i++) {
		step();
	}
	get_pwm(pwm);
	check_equal(pwm, 0, "失联 pwm");
	if (YawBiasAllocBench_GetRunState() != YB_RUN_ABORT) {
		fail("失联未标记中断");
	}

	if (g_bad_frame) {
		fail("诊断帧超过 UART 缓冲");
	}
	printf("PASS yaw bias flow: frames=%u max_frame=%u drop=%u\n",
		   g_yb_frames, g_max_frame, YawBiasAllocBench_GetUartDrop());
	return 0;
}
