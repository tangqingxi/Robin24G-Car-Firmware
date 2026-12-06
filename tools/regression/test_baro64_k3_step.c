/*
 * 64 Hz 纯气压 K3 候选的 3 s 高度低通阶跃回归（主机侧，实际 Baro64Est.c）。
 *
 * 零点后做 +850 mm、回零、-850 mm 三段，每段保持 30 s（约 10 个 3 s 时间
 * 常数），检查末段高度误差和垂速回零；另在 1 s / 3 s 处核对一阶响应比例，
 * 确认候选构建确实使用 3000 ms，而不是纯诊断版的 500 ms。
 * 所有代码注释使用中文。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "Baro64Est.h"
#include "FlightConfig.h"

#if !C_BARO64_K3_CAND
#error "本回归必须用 -DC_BARO64_K3_CAND=1 构建"
#endif
#if C_BARO64_K3_HEIGHT_TAU_MS != 3000
#error "K3 候选高度低通必须配置为 3000 ms"
#endif
#if C_BARO64_HEIGHT_TAU_MS != 500
#error "纯诊断版高度低通参数必须保持 500 ms"
#endif

volatile unsigned char uart_send_end = 1;
static unsigned int g_now;
static char g_last_b6[128];
static u32 g_seq;

unsigned int clock_time(void) { return g_now; }

unsigned char UartTrySend(unsigned char *dat, unsigned char len)
{
	if (len < sizeof(g_last_b6)) {
		memcpy(g_last_b6, dat, len);
		g_last_b6[len] = 0;
	}
	return 1;
}

static void feed(s32 pressure, u32 tick)
{
	BaroMeasureSample s;

	memset(&s, 0, sizeof(s));
	s.pressure_01pa = pressure;
	s.tick = tick;
	s.sequence = ++g_seq;
	g_now = tick;
	Baro64Est_OnSample(tick, &s);
}

static void run(s32 pressure, int samples)
{
	u16 pwm[4] = {0, 0, 0, 0};

	for (int i = 0; i < samples; i++) {
		feed(pressure, g_now + CLOCK_SYS_CLOCK_HZ / 64u);
		Baro64Est_Service(g_now, pwm);
	}
}

static void read_last(int *hb, int *h, int *vz, int *flags)
{
	int seq, p0, p1, p2, p3, p;
	unsigned int ptick;
	int dt;

	assert(g_last_b6[0] == 'B');
	assert(sscanf(g_last_b6 + 3,
				  "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d,%d,%x,%d,%d",
				  &seq, &p0, &p1, &p2, &p3, hb, h, vz, &p,
				  &ptick, &dt, flags) == 12);
}

static void near(const char *what, int got, int want, int tol)
{
	int d = got - want;

	if (d < 0) d = -d;
	if (d > tol) {
		printf("FAIL %s: got=%d want=%d tol=%d\n", what, got, want, tol);
		assert(0);
	}
}

int main(void)
{
	int hb, h, vz, flags;
	u32 tick;
	const int rate = CLOCK_SYS_CLOCK_HZ / 64u;

	Baro64Est_Init(0);
	g_now = 1000000;
	g_seq = 0;
	g_last_b6[0] = 0;

	/* 8 s 静置零点。 */
	for (int i = 0; i < 8 * 64 + 32; i++) {
		tick = g_now + rate;
		feed(1000000, tick);
		Baro64Est_Service(g_now, (u16[4]){0, 0, 0, 0});
	}
	read_last(&hb, &h, &vz, &flags);
	assert(flags & 0x03);
	near("zero h", h, 0, 2);

	/* +850 mm：压力降低 100 个 0.1 Pa 计数。 */
	run(999900, 64); /* 1 s，64 Hz 共 64 个样本 */
	read_last(&hb, &h, &vz, &flags);
	printf("+850mm t=1s h=%d vz=%d\n", h, vz);
	/* 3 s 一阶滤波在 1 s 约 28.3%，留 15–42% 的余量。 */
	if (h < 127 || h > 357) assert(0);
	run(999900, 128); /* 累计 3 s */
	read_last(&hb, &h, &vz, &flags);
	printf("+850mm t=3s h=%d vz=%d\n", h, vz);
	/* 3 s 一阶滤波在 3 s 约 63.2%，留 55–72% 的余量。 */
	if (h < 467 || h > 612) assert(0);
	run(999900, 27 * 64); /* 累计 30 s */
	read_last(&hb, &h, &vz, &flags);
	printf("+850mm t=30s h=%d hb=%d vz=%d\n", h, hb, vz);
	near("+850 h", h, 850, 2);
	near("+850 hb", hb, 850, 0);
	near("+850 vz", vz, 0, 5);

	/* 回零，保持 30 s。 */
	run(1000000, 30 * 64);
	read_last(&hb, &h, &vz, &flags);
	printf("zero t=30s h=%d vz=%d\n", h, vz);
	near("zero h", h, 0, 2);
	near("zero vz", vz, 0, 5);

	/* -850 mm，保持 30 s。 */
	run(1000100, 30 * 64);
	read_last(&hb, &h, &vz, &flags);
	printf("-850mm t=30s h=%d vz=%d\n", h, vz);
	near("-850 h", h, -850, 2);
	near("-850 vz", vz, 0, 5);

	/* 再回零，确认不会卡在负值。 */
	run(1000000, 30 * 64);
	read_last(&hb, &h, &vz, &flags);
	printf("zero again t=30s h=%d vz=%d\n", h, vz);
	near("zero again h", h, 0, 2);
	near("zero again vz", vz, 0, 5);

	printf("PASS baro64 k3 3s step: 1s/3s response, 30s convergence, vz return\n");
	return 0;
}
