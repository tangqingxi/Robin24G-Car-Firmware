/*
 * 饱和性能测量固件全链回归（真实 FlightLoop 入口）。
 *
 * 覆盖：
 *   1. 开机等待解锁，解锁后直接走正式目标力矩分配链；
 *   2. YBA 基础/四路实际 PWM、退让段、s_rp/s_yaw；
 *   3. 整拍计时包含诊断组帧/提交，UART 忙后累计最大值仍可读；
 *   4. 整拍 >5 ms、错过计划截止、调度跳过、UART 漏帧分别计数；
 *   5. 急停/失联清零，上锁期间大耗时和丢拍不污染下一轮解锁。
 * 所有注释使用中文。
 */
#include "test_bench_common.h"

#if !C_ALLOC_PERF_BENCH
#error "本回归必须用 -DC_ALLOC_PERF_BENCH=1 构建"
#endif

static void run_high(int n)
{
	int i;

	for (i = 0; i < n; i++) {
		rc_packet(250, 0);
		step();
	}
}

int main(void)
{
	u16 pwm[4];
	u32 obs_over5;
	u32 obs_deadline;

	// 上电等待解锁。
	step();
	if (YawBiasAllocBench_GetPhase() != 0) {
		fail("开机不是等待解锁");
	}
	get_pwm(pwm);
	check_equal(pwm, 0, "等待解锁 pwm");

	// 解锁后直接走正式控制链，不用微调键，也不跑自动档位。
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	if (YawBiasAllocBench_GetPhase() != 1) {
		fail("解锁后未进入记录");
	}
	if (!get_pwm(pwm)) {
		fail("解锁失败");
	}

	// 高油门 + 大目标角速度触发持续饱和。
	g_target[0] = 8192;
	g_target[1] = 8192;
	g_target[2] = 8192;
	run_high(60);
	if (g_yba_frames == 0) {
		fail("没有收到 YBA 帧");
	}
	if (yba_field(24) < 45 || yba_field(24) > 400) {
		printf("FAIL YBA base_pwm=%ld\n", yba_field(24));
		exit(1);
	}
	for (int i = 25; i <= 28; i++) {
		long v = yba_field(i);
		if (v < 0 || v > 400) fail("YBA 实际 PWM");
	}
	if (YawBiasAllocBench_GetSeg1Ticks()
		+ YawBiasAllocBench_GetSeg2Ticks() == 0) {
		fail("持续饱和未记录退让段");
	}
	if (yba_field(20) + yba_field(21) == 0) {
		fail("YBA 未上报退让段累计拍数");
	}

	// 组帧/提交耗时计入整拍；注入 5001 µs，同时制造 >5 ms 和
	// 错过计划截止的拍。
	g_uart_delay_ticks = FLIGHT_PERIOD_TICKS + 24u;
	run_high(60);
	if (yba_field(13) < 5001) {
		printf("FAIL 整拍计时未计入组帧 tmax=%ld\n", yba_field(13));
		exit(1);
	}
	if (yba_field(29) == 0) {
		fail("未统计整拍 >5 ms");
	}
	if (yba_field(30) == 0) {
		fail("未统计错过计划截止");
	}
	obs_over5 = (u32)yba_field(29);
	obs_deadline = (u32)yba_field(30);

	// UART 忙：控制继续，累计最大耗时仍保留。
	uart_send_end = 0;
	run_high(60);
	uart_send_end = 1;
	run_high(60);
	if (yba_field(16) < 5001 && yba_field(17) < 5001) {
		fail("UART 忙后累计最大耗时丢失");
	}

	// 上锁期间的丢拍和大耗时不能污染下一轮。
	rc_packet(-307, FLIGHT_EVENT_ESTOP);
	step();
	g_now += 3u * FLIGHT_PERIOD_TICKS;
	step();
	g_uart_delay_ticks = 0;
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	if (!get_pwm(pwm)) fail("重新解锁失败");
	run_high(60);
	if (yba_field(13) != 0) {
		printf("FAIL 新轮 tmax=%ld\n", yba_field(13));
		exit(1);
	}
	if (yba_field(23) != 0) {
		printf("FAIL 新轮 miss=%ld\n", yba_field(23));
		exit(1);
	}
	if (yba_field(29) != 0 || yba_field(30) != 0) {
		fail("新轮 >5 ms / 截止计数未清零");
	}

	// 失联清零。
	for (int i = 0; i < 130; i++) {
		step();
	}
	get_pwm(pwm);
	check_equal(pwm, 0, "失联 pwm");
	if (get_pwm(pwm)) {
		fail("失联仍解锁");
	}

	if (g_bad_frame) {
		fail("诊断帧超过 UART 缓冲");
	}
	printf("PASS alloc perf flow: frames=%u max_frame=%u s1=%u s2=%u "
		   "over5=%u deadline=%u\n",
		   g_yb_frames, g_max_frame,
		   YawBiasAllocBench_GetSeg1Ticks(),
		   YawBiasAllocBench_GetSeg2Ticks(),
		   obs_over5, obs_deadline);
	return 0;
}
