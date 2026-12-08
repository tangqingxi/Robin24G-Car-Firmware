/*
 * 两个台架诊断回归共用的主机桩。
 *
 * 只提供 FlightLoop 所需的最小外部函数和 UART 捕获；测试主文件
 * 分别用 -DC_YAW_BIAS_BENCH=1 或 -DC_ALLOC_PERF_BENCH=1 构建。
 */
#ifndef TEST_BENCH_COMMON_H
#define TEST_BENCH_COMMON_H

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
#if C_ATT_KP_BENCH
#include "AttitudeKpBench.h"
#endif

#if !(C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH || C_ATT_KP_BENCH)
#error "本回归必须打开一个台架诊断构建"
#endif

unsigned short LFmotDuty;
unsigned short LBmotDuty;
unsigned short RBmotDuty;
unsigned short RFmotDuty;
volatile unsigned char uart_send_end = 1;

void User_pwm_init_func(void) {}
void Update4MotPwmDuty(void) {}

static unsigned int g_yb_frames;
static unsigned int g_ybs_frames;
static unsigned int g_yba_frames;
static unsigned int g_max_frame;
static int g_bad_frame;
static char g_last_ybs[256];
static char g_last_yba[256];
#if C_ATT_KP_BENCH
static u8 g_last_attk[128];
static u8 g_last_attk_len;
#endif
static u32 g_uart_delay_ticks;
static u32 g_now = 1000000;

u8 UartTrySend(u8 *d, u8 n)
{
	// 模拟诊断组帧/提交占用的 CPU 时间；忙时也要先计入，随后才丢弃。
#if C_ATT_KP_BENCH
	if (n >= 4 && d[0] == 'A' && d[1] == 'T'
		&& d[2] == 'K' && n <= sizeof(g_last_attk)) {
		memcpy(g_last_attk, d, n);
		g_last_attk_len = n;
	}
#endif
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
		} else if (n >= 4 && d[2] == 'S' && d[3] == ',') {
			if (n < sizeof(g_last_ybs)) {
				memcpy(g_last_ybs, d, n);
				g_last_ybs[n] = 0;
			}
			g_ybs_frames++;
		}
		g_yb_frames++;
	}
#if C_ALLOC_PERF_BENCH
	if (n >= 164) {
#else
	if (n >= 152) {
#endif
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
	out->raw_gyro[2] = 100;
	return 0;
}

void AttitudeEstimate_Init(AttitudeEstimate *a) { memset(a, 0, sizeof(*a)); }
u8 AttitudeEstimate_Update(AttitudeEstimate *a, const s32 acc[3],
						   const s32 gyr[3], u32 tick, u32 dt)
{
	(void)a; (void)acc; (void)gyr; (void)tick; (void)dt;
	return 1;
}
#if C_ATT_KP_BENCH
u8 AttitudeEstimate_UpdateKp(AttitudeEstimate *a, const s32 acc[3],
							 const s32 gyr[3], u32 tick, u32 dt,
							 att_i32 kp_q15)
{
	(void)a; (void)acc; (void)gyr; (void)tick; (void)dt; (void)kp_q15;
	return 1;
}
#endif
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
void AttitudeControl_Update(AttitudeControl *ac, const euler_q_t *att,
							unsigned char armed, s32 total_thrust_q16,
							u32 dt_ticks)
{
	(void)armed; (void)total_thrust_q16; (void)dt_ticks;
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

static void check_equal(const u16 pwm[4], u16 want, const char *what)
{
	if (pwm[0] != want || pwm[1] != want
		|| pwm[2] != want || pwm[3] != want) {
		printf("FAIL %s pwm=%u/%u/%u/%u want=%u\n", what,
			   pwm[0], pwm[1], pwm[2], pwm[3], want);
		exit(1);
	}
}

static long bench_field(const char *frame, int idx)
{
	char buf[256];
	char *p;
	int n = 0;

	if (!frame || !frame[0]) {
		return -1;
	}
	strncpy(buf, frame, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (p = strtok(buf, ","); p; p = strtok(NULL, ",")) {
		if (n == idx) {
			return strtol(p, NULL, 10);
		}
		n++;
	}
	return -1;
}

static long ybs_field(int idx) { return bench_field(g_last_ybs, idx); }
static long yba_field(int idx) { return bench_field(g_last_yba, idx); }

static void run_keepalive(int n)
{
	int i;

	for (i = 0; i < n; i++) {
		rc_packet(0, 0);
		step();
	}
}

#if C_YAW_BIAS_BENCH
static void run_until_step(u8 want, const char *what)
{
	int i;

	for (i = 0; i < 3000; i++) {
		if (YawBiasAllocBench_GetRunState() == YB_RUN_RUNNING
			&& YawBiasAllocBench_GetStep() == want) {
			return;
		}
		rc_packet(0, 0);
		step();
	}
	printf("FAIL wait step %u (%s), got state=%u step=%u\n", want, what,
		   YawBiasAllocBench_GetRunState(), YawBiasAllocBench_GetStep());
	exit(1);
}
#endif

#endif /* TEST_BENCH_COMMON_H */
