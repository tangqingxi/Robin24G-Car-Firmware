/*
 * 桨风压力测量 PM 全链主机回归（走真实 FlightLoop 入口）。
 *
 * 覆盖：BaroMeasure 在多个控制拍重复返回同一 seq/pressure_tick 时，
 * 每个新样本只生成一条 PM；帧保留首次锁存的 PWM/tick；串口忙、同 seq
 * 重现、后续发送成功、被下一个新样本覆盖时的 pm_drop。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightLoop.h"
#include "FlightConfig.h"
#include "FlightSafety.h"
#include "BaroPwmMeasure.h"
#include "RcInput.h"
#include "AttitudeControl.h"
#include "RateControl.h"
#include "AttitudeEstimate.h"
#include "UserEuler.h"
#include "ImuMeasure.h"
#include "my_t3488.h"

#if !C_BARO_PWM_MEASURE
#error "本回归必须用 -DC_BARO_PWM_MEASURE=1 构建"
#endif

/* 板端全局与低层桩。 */
unsigned short LFmotDuty;
unsigned short LBmotDuty;
unsigned short RBmotDuty;
unsigned short RFmotDuty;
volatile unsigned char uart_send_end = 1;

void User_pwm_init_func(void) {}
void Update4MotPwmDuty(void) {}

/* PM 捕获：只保留 PM 帧，忽略同链路上的 B6/K6。 */
#define PM_CAPTURE_MAX 160
static char g_pm[PM_CAPTURE_MAX][160];
static int g_pm_count;
static int g_send_ok = 1;

unsigned char UartTrySend(unsigned char *d, unsigned char n)
{
	if (!g_send_ok) return 0;
	if (n >= 4 && d[0] == 'P' && d[1] == 'M' && d[2] == ','
		&& g_pm_count < PM_CAPTURE_MAX) {
		if (n >= sizeof(g_pm[0])) n = sizeof(g_pm[0]) - 1;
		memcpy(g_pm[g_pm_count], d, n);
		g_pm[g_pm_count][n] = 0;
		g_pm_count++;
	}
	return 1;
}

/* 可调板端时间。 */
static u32 g_now = 1000000;
unsigned int clock_time(void) { return g_now; }

/* IMU / 姿态桩：固定返回有效读数和就绪姿态。 */
u8 t3488_bench_init(u8 lpf, u8 *rb)
{
	(void)lpf;
	if (rb) *rb = 3;
	return 0;
}

u8 ImuMeasure_Update(ImuMeasure *m, ImuSample *out)
{
	(void)m;
	memset(out, 0, sizeof(*out));
	out->tick = g_now;
	out->dt_ticks = FLIGHT_PERIOD_TICKS;
	return 0;
}
void ImuMeasure_Init(ImuMeasure *m) { memset(m, 0, sizeof(*m)); }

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
void AttitudeControl_ClearOutputs(AttitudeControl *ac) { (void)ac; }
void AttitudeControl_Update(AttitudeControl *ac, const euler_q_t *att)
{
	(void)att;
	ac->tgt_rate[0] = 0;
	ac->tgt_rate[1] = 0;
	ac->tgt_rate[2] = 0;
}
void RateControl_Init(RateControl *rc) { memset(rc, 0, sizeof(*rc)); }
void RateControl_ClearOutputs(RateControl *rc)
{
	rc->corr[0] = 0;
	rc->corr[1] = 0;
	rc->corr[2] = 0;
}
void RateControl_Update(RateControl *rc, const int target[3], const int gyro[3])
{
	(void)target; (void)gyro;
	rc->corr[0] = 0;
	rc->corr[1] = 0;
	rc->corr[2] = 0;
}

/*
 * 气压测量桩：模拟真实 BaroMeasure_Service 推进状态时，GetSample 在
 * 多个控制拍重复返回同一个有效样本；hold 归零后才产生新 seq。
 */
static BaroMeasureSample g_sample;
static u32 g_seq;
static int g_hold;
static int g_hold_set = 2;  // 新样本后再重复 2 拍，共 3 拍
static s32 g_pa_next = 1000000;

void BaroMeasure_Init(u32 now)
{
	(void)now;
	memset(&g_sample, 0, sizeof(g_sample));
	g_seq = 0;
	g_hold = 0;
	g_pa_next = 1000000;
}

u8 BaroMeasure_Service(u32 now, u32 next_tick)
{
	(void)now; (void)next_tick;
	return 1;
}

u8 BaroMeasure_GetSample(u32 now, BaroMeasureSample *out)
{
	if (g_hold > 0) {
		g_hold--;
		*out = g_sample;
		return 1;
	}
	g_seq++;
	g_sample.pressure_01pa = g_pa_next;
	g_sample.raw_pressure = 0;
	g_sample.raw_temp = 93000;
	g_sample.tick = now;
	g_sample.temp_tick = now;
	g_sample.sequence = g_seq;
	g_hold = g_hold_set;
	*out = g_sample;
	return 1;
}

static void fail(const char *what)
{
	printf("FAIL %s\n", what);
	exit(1);
}

static void step1(void)
{
	g_now += FLIGHT_PERIOD_TICKS;
	FlightLoop_Process();
}

static void run(int n)
{
	for (int i = 0; i < n; i++) step1();
}

static void rc_packet(int throttle, unsigned short key)
{
	unsigned short fb = (unsigned short)(0x1000 + throttle * 10);
	FlightLoop_OnRcPacket(0x1000, 0x1000, fb, 0x1000, key);
}

static void run_keepalive(int n, int throttle, unsigned short key)
{
	for (int i = 0; i < n; i++) {
		if (i % 30 == 0) rc_packet(throttle, key);
		step1();
	}
}

static u16 thrust_of(int cmd)
{
	int t = 190 + (cmd * 140) / 307;
	if (t > 340) t = 340;
	if (t < 60) t = 60;
	return (u16)t;
}

static long pm_field(const char *frame, int idx, int base)
{
	char buf[160];
	char *p;
	int n = 0;

	strncpy(buf, frame, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (p = strtok(buf, ","); p; p = strtok(NULL, ",")) {
		if (n == idx) return strtol(p, NULL, base);
		n++;
	}
	return -1;
}

int main(void)
{
	u8 armed;
	u16 pwm[4];
	long prev_seq = -1;
	long prev_tick = -1;
	u32 seq_busy;
	u32 seq_replace;
	u32 ctrl_tick_busy;
	long pwm_busy;
	long pwm_replace;

	FlightLoop_Init();
	run(1750);  // 8 s 零点；期间 PM 也会发送，稍后清空捕获
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step1();
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (!armed) fail("not armed");
	rc_packet(0, 0);
	step1();

	/* 串口畅通：64 个新样本，每个重复 3 拍，应得 64 条唯一 PM。 */
	g_pm_count = 0;
	g_send_ok = 1;
	g_hold = 0;
	g_hold_set = 2;
	g_pa_next = 1000000;
	run_keepalive(64 * 3, 0, 0);
	if (g_pm_count != 64) fail("PM count with duplicates");
	for (int i = 0; i < g_pm_count; i++) {
		long seq = pm_field(g_pm[i], 2, 10);
		long tick = pm_field(g_pm[i], 1, 16);
		long p = pm_field(g_pm[i], 3, 10);
		if (seq <= prev_seq || tick <= prev_tick)
			fail("duplicate PM frame");
		if (pm_field(g_pm[i], 5, 10) != thrust_of(0)
			|| pm_field(g_pm[i], 8, 10) != thrust_of(0))
			fail("PM latched wrong PWM");
		if (p != 1000000) fail("PM pressure changed");
#if C_BARO_PWM_LINEAR_COMP
		// 补偿开启时 PM 仍回传原始温补压力，HB 应为补偿后的正值。
		if (p != 1000000) fail("linear comp changed raw pressure");
		if (pm_field(g_pm[i], 9, 10) <= 0)
			fail("linear comp HB not positive");
#endif
		prev_seq = seq;
		prev_tick = tick;
	}
	if (BaroPwmMeasure_GetDrop() != 0) fail("unexpected drop");

	/* 串口忙 + 同 seq 重现 + 后续发送成功：不应丢帧。 */
	g_pm_count = 0;
	g_send_ok = 0;
	g_hold = 0;
	g_hold_set = 5;
	rc_packet(100, 0);
	step1();
	seq_busy = g_seq;
	ctrl_tick_busy = g_now;
	// 同一 seq 重现期间实际换油门，PM 仍应保留首次锁存的 PWM。
	step1();
	rc_packet(150, 0);
	step1();
	rc_packet(200, 0);
	step1();
	g_send_ok = 1;
	step1();  // 仍是同一 seq，PM Service 发送原待发帧
	if (g_pm_count != 1) fail("busy PM not sent");
	if (pm_field(g_pm[0], 2, 10) != (long)seq_busy) fail("busy seq");
	if (pm_field(g_pm[0], 4, 16) != (long)ctrl_tick_busy)
		fail("busy ctrl_tick changed");
	for (int i = 0; i < 4; i++) {
		pwm_busy = pm_field(g_pm[0], 5 + i, 10);
		if (pwm_busy != thrust_of(100))
			fail("busy PWM not first latched");
	}
	if (pm_field(g_pm[0], 13, 10) != 0) fail("busy drop should be 0");

	/* 新样本覆盖尚未发出的旧帧：只计一次丢帧。 */
	g_pm_count = 0;
	g_send_ok = 0;
	g_hold = 0;
	g_hold_set = 5;
	rc_packet(150, 0);
	step1();
	step1();
	rc_packet(200, 0);
	g_hold = 0;
	step1();  // 新 seq 替换旧待发帧
	seq_replace = g_seq;
	g_send_ok = 1;
	step1();
	if (g_pm_count != 1) fail("replacement PM not sent");
	if (pm_field(g_pm[0], 2, 10) != (long)seq_replace)
		fail("replacement seq");
	pwm_replace = pm_field(g_pm[0], 5, 10);
	if (pwm_replace != thrust_of(200)) fail("replacement PWM");
	if (pm_field(g_pm[0], 13, 10) != 1) fail("replacement drop");
	if (BaroPwmMeasure_GetDrop() != 1) fail("drop counter total");

	printf("PASS baro pwm measure flow: 64 unique PM, busy retry, "
		   "duplicate seq ignored, replacement drop=1\n");
	return 0;
}
