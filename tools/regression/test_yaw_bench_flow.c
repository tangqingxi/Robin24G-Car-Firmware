/*
 * 联合台架诊断全链回归（真实 FlightLoop 入口）。
 *
 * 覆盖：
 *   1. 上锁时用微调键进入/切换偏航零偏测量和饱和性能模式；
 *   2. 偏航零偏模式的停桨/176/230/176 档位和实际 PWM；
 *   3. 解锁状态禁止切换模式；
 *   4. UART 忙时控制继续运行，诊断帧只累计丢弃；
 *   5. 急停、失联和上锁后四路 PWM 清零；
 *   6. 饱和性能模式仍走正式目标力矩分配路径。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightLoop.h"
#include "FlightConfig.h"
#include "model.h"
#include "FlightSafety.h"
#include "RcInput.h"
#include "AttitudeControl.h"
#include "MotorMixer.h"
#include "AttitudeEstimate.h"
#include "UserEuler.h"
#include "ImuMeasure.h"
#include "my_t3488.h"
#include "YawBiasAllocBench.h"

#if !C_YAW_BIAS_ALLOC_BENCH
#error "本回归必须用 -DC_YAW_BIAS_ALLOC_BENCH=1 构建"
#endif

unsigned short LFmotDuty;
unsigned short LBmotDuty;
unsigned short RBmotDuty;
unsigned short RFmotDuty;
volatile unsigned char uart_send_end = 1;

void User_pwm_init_func(void) {}
void Update4MotPwmDuty(void) {}

static unsigned int g_yb_frames;
static unsigned int g_yba_frames;
static unsigned int g_max_frame;
static int g_bad_frame;
static char g_last_yba[160];
static u32 g_uart_delay_ticks;
static u32 g_now = 1000000;
u8 UartTrySend(u8 *d, u8 n)
{
	// 模拟诊断组帧/提交占用的 CPU 时间；忙时也要先计入，随后才丢弃。
	if (n >= 3 && d[0] == 'Y' && d[1] == 'B') {
		if (g_uart_delay_ticks) {
			g_now += g_uart_delay_ticks;
		}
		if (n >= 4 && d[2] == 'A' && d[3] == ',') {
			if (n < sizeof(g_last_yba)) {
				memcpy(g_last_yba, d, n);
				g_last_yba[n] = 0;
			}
			g_yba_frames++;
		}
		g_yb_frames++;
	}
	if (n >= 152) {
		g_bad_frame = 1;
	}
	if (n > g_max_frame) {
		g_max_frame = n;
	}
	if (!uart_send_end) {
		return 0;
	}
	return 1;
}

unsigned int clock_time(void) { return g_now; }

static int g_gyro[3];
static int g_target[3];

u8 t3488_bench_init(u8 lpf, u8 *rb)
{
	(void)lpf;
	if (rb) *rb = 3;
	return 0;
}

void ImuMeasure_Init(ImuMeasure *m) { memset(m, 0, sizeof(*m)); }
u8 ImuMeasure_Update(ImuMeasure *m, ImuSample *out)
{
	(void)m;
	memset(out, 0, sizeof(*out));
	out->tick = g_now;
	out->dt_ticks = FLIGHT_PERIOD_TICKS;
	out->gyro_q10[0] = g_gyro[0];
	out->gyro_q10[1] = g_gyro[1];
	out->gyro_q10[2] = g_gyro[2];
	return 0;
}

void AttitudeEstimate_Init(AttitudeEstimate *a) { memset(a, 0, sizeof(*a)); }
u8 AttitudeEstimate_Update(AttitudeEstimate *a, const s32 acc[3],
						   const s32 gyr[3], u32 tick, u32 dt)
{
	(void)a; (void)acc; (void)gyr; (void)tick; (void)dt;
	return 1;
}
u8 AttitudeEstimate_IsReady(const AttitudeEstimate *a) { (void)a; return 1; }
const euler_q_t *AttitudeEstimate_GetState(const AttitudeEstimate *a)
{
	static euler_q_t q;
	(void)a;
	memset(&q, 0, sizeof(q));
	q.q[0] = 32767;
	q.ready = 1;
	return &q;
}

void AttitudeControl_Init(AttitudeControl *ac) { memset(ac, 0, sizeof(*ac)); }
void AttitudeControl_OnStick(AttitudeControl *ac, const int cmd[4])
{
	(void)ac; (void)cmd;
}
void AttitudeControl_Inhibit(AttitudeControl *ac) { (void)ac; }
void AttitudeControl_ClearOutputs(AttitudeControl *ac)
{
	ac->tgt_rate[0] = 0;
	ac->tgt_rate[1] = 0;
	ac->tgt_rate[2] = 0;
}
void AttitudeControl_Update(AttitudeControl *ac, const euler_q_t *att)
{
	(void)att;
	ac->tgt_rate[0] = g_target[0];
	ac->tgt_rate[1] = g_target[1];
	ac->tgt_rate[2] = g_target[2];
}

static void fail(const char *what)
{
	printf("FAIL %s\n", what);
	exit(1);
}

static void step(void)
{
	g_now += FLIGHT_PERIOD_TICKS;
	FlightLoop_Process();
}

static void rc_packet(int throttle, unsigned short key)
{
	unsigned short fb = (unsigned short)(0x1000 + throttle * 10);
	FlightLoop_OnRcPacket(0x1000, 0x1000, fb, 0x1000, key);
}

static u8 get_pwm(u16 pwm[4])
{
	u8 armed;

	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	return armed;
}

static void run_until_phase(u8 want, int max_ticks, const char *what)
{
	int i;

	for (i = 0; i < max_ticks; i++) {
		if (YawBiasAllocBench_GetPhase() == want) {
			return;
		}
		// 保持遥控包有效，避免 200 ms 指令超时提前上锁。
		rc_packet(0, 0);
		step();
	}
	printf("FAIL wait phase %u (%s), got %u\n", want, what,
		   YawBiasAllocBench_GetPhase());
	exit(1);
}

static void check_equal(const u16 pwm[4], u16 want, const char *what)
{
	if (pwm[0] != want || pwm[1] != want
		|| pwm[2] != want || pwm[3] != want) {
		printf("FAIL %s pwm=%u/%u/%u/%u want=%u\n", what,
			   pwm[0], pwm[1], pwm[2], pwm[3], want);
		exit(1);
	}
}

static long yba_field(int idx)
{
	char buf[160];
	char *p;
	int n = 0;

	if (!g_last_yba[0]) {
		return -1;
	}
	strncpy(buf, g_last_yba, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (p = strtok(buf, ","); p; p = strtok(NULL, ",")) {
		if (n == idx) {
			return strtol(p, NULL, 10);
		}
		n++;
	}
	return -1;
}

int main(void)
{
	u16 pwm[4];
	u8 armed;
	int i;

	memset(g_gyro, 0, sizeof(g_gyro));
	memset(g_target, 0, sizeof(g_target));

	FlightLoop_Init();
	step();

	/* 上锁时按微调键进入偏航零偏测量模式。 */
	rc_packet(0, YB_ENTRY_KEY);
	step();
	if (YawBiasAllocBench_GetMode() != YB_MODE_YAW_BIAS) {
		fail("enter yaw bias mode");
	}
	/* 解锁状态再按一次：模式必须保持不变。 */
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	if (!get_pwm(pwm)) fail("not armed");
	rc_packet(0, YB_ENTRY_KEY);
	step();
	if (YawBiasAllocBench_GetMode() != YB_MODE_YAW_BIAS) {
		fail("mode switched while armed");
	}

	/* 停桨 → 176 → 停桨 → 230 → 停桨 → 176 → 停桨。 */
	run_until_phase(1, 400, "low");
	for (i = 0; i < 2; i++) {
		rc_packet(0, 0);
		step();
	}
	get_pwm(pwm);
	check_equal(pwm, 176, "low pwm");

	run_until_phase(2, 400, "stop after low");
	for (i = 0; i < 2; i++) {
		rc_packet(0, 0);
		step();
	}
	get_pwm(pwm);
	check_equal(pwm, 0, "stop pwm after low");

	run_until_phase(3, 400, "high");
	for (i = 0; i < 2; i++) {
		rc_packet(0, 0);
		step();
	}
	get_pwm(pwm);
	check_equal(pwm, 230, "high pwm");

	run_until_phase(5, 600, "low repeat");
	for (i = 0; i < 2; i++) {
		rc_packet(0, 0);
		step();
	}
	get_pwm(pwm);
	check_equal(pwm, 176, "repeat low pwm");

	/* UART 忙时控制继续：仍处于 176 档。 */
	uart_send_end = 0;
	for (i = 0; i < 30; i++) {
		rc_packet(0, 0);
		step();
	}
	get_pwm(pwm);
	check_equal(pwm, 176, "pwm with uart busy");
	uart_send_end = 1;
	if (YawBiasAllocBench_GetUartDrop() == 0) {
		fail("uart busy did not count drop");
	}

	/* 急停清零。 */
	rc_packet(-307, FLIGHT_EVENT_ESTOP);
	step();
	get_pwm(pwm);
	check_equal(pwm, 0, "estop pwm");
	if (get_pwm(pwm)) fail("estop still armed");

	/* 上锁时切到饱和性能模式，再解锁走正式分配链。 */
	rc_packet(0, YB_ENTRY_KEY);
	step();
	if (YawBiasAllocBench_GetMode() != YB_MODE_SAT_PERF) {
		fail("enter sat perf mode");
	}
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	if (!get_pwm(pwm)) fail("sat perf not armed");
	if (YawBiasAllocBench_GetPhase() != 1) {
		fail("sat perf phase");
	}
	g_target[0] = 1024;
	g_target[1] = 1024;
	g_target[2] = 1024;
	rc_packet(0, 0);
	step();
	get_pwm(pwm);
	if (!(pwm[2] > pwm[3] && pwm[0] > pwm[1])) {
		fail("sat perf direction");
	}

	/* 组帧/提交耗时计入整拍：注入 480 tick（20 µs），
	 * YBA 的 tmax 应至少 5020 µs。 */
	g_uart_delay_ticks = 480;
	for (i = 0; i < 60; i++) {
		rc_packet(0, 0);
		step();
	}
	if (g_yba_frames == 0) fail("no YBA frame");
	if (yba_field(13) < 20) {
		printf("FAIL frame time not counted tmax=%ld", yba_field(13));
		putchar(10);
		exit(1);
	}
	if (yba_field(24) < 60 || yba_field(24) > 340) {
		fail("YBA base pwm");
	}
	for (i = 25; i <= 28; i++) {
		long v = yba_field(i);
		if (v < 45 || v > 400) fail("YBA actual pwm");
	}

	/* UART 忙：控制继续，累计最大耗时仍保留。 */
	uart_send_end = 0;
	for (i = 0; i < 60; i++) {
		rc_packet(0, 0);
		step();
	}
	uart_send_end = 1;
	for (i = 0; i < 60; i++) {
		rc_packet(0, 0);
		step();
	}
	if (yba_field(16) < 20 && yba_field(17) < 20) {
		fail("busy max not preserved");
	}

	/* 上锁期间的大耗时/丢拍不能污染下一轮解锁。 */
	rc_packet(-307, FLIGHT_EVENT_ESTOP);
	step();
	g_now += 3u * FLIGHT_PERIOD_TICKS;  // 制造调度丢拍
	step();
	g_uart_delay_ticks = 0;
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	if (!get_pwm(pwm)) fail("re-arm after estop");
	for (i = 0; i < 60; i++) {
		rc_packet(0, 0);
		step();
	}
	if (yba_field(13) > 0) {
		printf("FAIL new round tmax=%ld", yba_field(13));
		putchar(10);
		exit(1);
	}
	if (yba_field(23) != 0) {
		printf("FAIL new round miss=%ld", yba_field(23));
		putchar(10);
		exit(1);
	}

	/* 失联清零。 */
	for (i = 0; i < 130; i++) step();
	get_pwm(pwm);
	check_equal(pwm, 0, "link loss pwm");
	if (get_pwm(pwm)) fail("link loss still armed");

	if (g_bad_frame || g_max_frame >= 152) {
		fail("diagnostic frame too long");
	}
	printf("PASS yaw bench flow: mode=%u frames=%u max_frame=%u uart_drop=%u",
		   YawBiasAllocBench_GetMode(), g_yb_frames, g_max_frame,
		   YawBiasAllocBench_GetUartDrop());
	putchar(10);
	return 0;
}
