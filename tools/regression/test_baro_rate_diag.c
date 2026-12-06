/*
 * 气压采样率/控制时序诊断主机回归。
 *
 * 覆盖 8 Hz 有效样本计数、HB 计数、100 ms/1 s 报告、间隔中位数/最大值、
 * 阶段耗时、控制拍余量和帧长；不依赖真实 LPC2623。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "BaroRateDiag.h"
#include "BaroAltitude.h"
#include "FlightConfig.h"

volatile unsigned char uart_send_end = 1;
static unsigned int g_now;
static char g_frames[128][128];
static unsigned int g_frame_n;
static u8 g_seq;

unsigned int clock_time(void) { return g_now; }

void BaroAltitude_Init(BaroAltitude *a)
{
	memset(a, 0, sizeof(*a));
}
u8 BaroAltitude_Update(BaroAltitude *a, const BaroMeasureSample *s,
					   u32 now, u8 valid)
{
	(void)a; (void)s; (void)now; return valid ? 1 : 0;
}

u32 BaroMeasure_GetNotReadyCount(void) { return 2; }
u32 BaroMeasure_GetReadFailCount(void) { return 1; }
u32 BaroMeasure_GetDeferCount(void) { return 3; }
u32 BaroMeasure_GetRetrySuccessCount(void) { return 4; }
u32 BaroMeasure_GetRetryExhaustedCount(void) { return 0; }
u32 BaroMeasure_GetTempUpdateCount(void) { return 5; }
void BaroMeasure_GetTiming(BaroMeasureTiming *out)
{
	out->ready_max_us = 100;
	out->pressure_max_us = 200;
	out->temp_max_us = 150;
	out->compensate_max_us = 50;
}
void BaroMeasure_GetConfigRegs(u8 *prs, u8 *tmp, u8 *meas)
{
	*prs = 0x23;
	*tmp = 0x01;
	*meas = 0x07;
}

unsigned char UartTrySend(unsigned char *dat, unsigned char len)
{
	if (g_frame_n >= sizeof(g_frames) / sizeof(g_frames[0])) return 0;
	if (len >= sizeof(g_frames[0])) return 0;
	memcpy(g_frames[g_frame_n], dat, len);
	g_frames[g_frame_n][len] = 0;
	g_frame_n++;
	return 1;
}

static const char *last_prefix(const char *prefix)
{
	for (int i = (int)g_frame_n - 1; i >= 0; i--) {
		if (strncmp(g_frames[i], prefix, strlen(prefix)) == 0)
			return g_frames[i];
	}
	return NULL;
}

int main(void)
{
	BaroMeasureSample sample = {0};
	u32 period = CLOCK_SYS_CLOCK_HZ / 200u;
	u32 sample_period = CLOCK_SYS_CLOCK_HZ / 8u;
	u32 next_sample;
	const char *br;
	const char *bf;
	const char *bc;
	const char *be;
	int bseq, cfg, elapsed, samples, hb, rate, median, maxms, dups, flags;
	int full, remain, over5, missed, late, uart, ready, press, temp, comp;
	int bc_prs, bc_tmp, bc_meas;
	int be_notready, be_readfail, be_defer, be_retry, be_exhaust, be_temp;

	BaroRateDiag_Init(0);
	g_now = 0;
	g_frame_n = 0;
	next_sample = sample_period;

	for (u32 t = 0; t < 1200000u * 24u; t += period) {
		g_now = t;
		BaroRateDiag_Begin(t, t);
		if (g_now >= next_sample) {
			sample.tick = g_now;
			sample.sequence = ++g_seq;
			BaroRateDiag_OnSample(g_now, &sample);
			next_sample += sample_period;
		}
		BaroRateDiag_End(t + period, t + 2u * period, 1);
	}

	br = last_prefix("BR,");
	bf = last_prefix("BF,");
	bc = last_prefix("BC,");
	be = last_prefix("BE,");
	assert(br && bf && bc && be);

	assert(sscanf(br + 3, "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
				  &bseq, &cfg, &elapsed, &samples, &hb, &rate,
				  &median, &maxms, &dups, &flags) == 10);
	assert(cfg == 8 && elapsed >= 1000);
	assert(samples >= 7 && hb >= 7);
	assert(rate >= 700 && rate <= 900);
	assert(median == 126 && maxms >= 125 && dups == 0);

	assert(sscanf(bf + 3, "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d",
				  &bseq, &ready, &press, &temp, &comp,
				  &uart, &full, &flags) == 8);
	assert(ready == 100 && press == 200 && temp == 150 && comp == 50);

	assert(sscanf(bc + 3, "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
				  &bseq, &bc_prs, &bc_tmp, &bc_meas, &full, &remain,
				  &over5, &missed, &late, &uart, &flags) == 11);
	assert(bc_prs == 0x23 && bc_tmp == 0x01 && bc_meas == 0x07);
	assert(full >= 0 && remain >= 0 && over5 == 0 && missed == 1);

	assert(sscanf(be + 3, "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d",
				  &bseq, &be_notready, &be_readfail, &be_defer,
				  &be_retry, &be_exhaust, &be_temp, &flags) == 8);
	assert(be_notready == 2 && be_readfail == 1 && be_defer == 3);

	for (unsigned int i = 0; i < g_frame_n; i++) {
		assert(strlen(g_frames[i]) <= 90);
	}
	printf("PASS baro rate diag: 8 Hz windows, HB, phases, margin, frames\n");
	printf("RESULT OK\n");
	return 0;
}
