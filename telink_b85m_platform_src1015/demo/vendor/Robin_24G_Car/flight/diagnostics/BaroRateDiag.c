#include "FlightConfig.h"

#if C_BARO_RATE_DIAG
#include "BaroRateDiag.h"
#include "BaroAltitude.h"
#include "UserUart.h"
#ifdef FLIGHT_HOST_TEST
extern unsigned int clock_time(void);
#else
#include "driver.h"
#endif

/* 电机诊断固定 64 Hz，8 个 4 ms 桶足够覆盖 16 ms 中位间隔并省 RAM；
 * 其他诊断保留 64 桶，兼容 8/4 Hz 的长间隔。 */
#if C_BARO64_MOTOR_DIAG
#define BRD_HIST_BINS      8u
#else
#define BRD_HIST_BINS      64u
#endif
#define BRD_HIST_MS        4u
#define BRD_FLAG_SAMPLES   0x01u
#define BRD_FLAG_CONT      0x02u
#define BRD_FLAG_OVER5     0x04u

typedef struct {
	u32 tick;
	u32 elapsed_ms;
	u32 samples;
	u32 hb;
	u32 dups;
	u32 rate_x100;
	u32 median_ms;
	u32 max_ms;
	u32 not_ready;
	u32 read_fail;
	u32 defer;
	u32 retry;
	u32 retry_exhaust;
	u32 temp_updates;
	u32 full_max_us;
	u32 remain_min_us;
	u32 late_max_us;
	u32 uart_max_us;
	u16 missed;
	u16 over5;
	u8  prs_cfg;
	u8  tmp_cfg;
	u8  meas_cfg;
	u8  flags;
	BaroMeasureTiming phase;
} BaroRateReport;

static u8  s_inited;
static u32 s_report_start;
static u32 s_last_tick;
static u32 s_last_seq;
static u8  s_have_last;
static u8 s_hist[BRD_HIST_BINS];
static u32 s_samples;
static u32 s_hb;
static u32 s_dups;
static u32 s_max_interval_ticks;

static u32 s_entry;
static u32 s_planned;
static u32 s_full_max_ticks;
static u32 s_remain_min_ticks;
static u32 s_late_max_ticks;
static u32 s_uart_max_ticks;
static u16 s_over5;

static BaroAltitude s_alt;
static BaroRateReport s_rep;
static u8 s_br_pending;
static u8 s_be_pending;
static u8 s_bc_pending;
static u8 s_bf_pending;
static u32 s_seq;
static u32 s_tx_drop;
static char s_frame[96];

static char *brd_put_str(char *p, const char *s)
{
	while (*s) *p++ = *s++;
	return p;
}

static char *brd_put_u32(char *p, u32 v)
{
	char tmp[10];
	u8 n = 0;

	if (!v) {
		*p++ = '0';
		return p;
	}
	while (v && n < sizeof(tmp)) {
		tmp[n++] = (char)('0' + v % 10u);
		v /= 10u;
	}
	while (n) *p++ = tmp[--n];
	return p;
}

static char *brd_put_hex32(char *p, u32 v)
{
	static const char hex[] = "0123456789ABCDEF";
	s8 i;

	for (i = 7; i >= 0; i--) *p++ = hex[(v >> (i * 4)) & 0x0Fu];
	return p;
}

static u32 brd_median_ms(void)
{
	u32 total = 0;
	u32 half;
	u8 i;

	for (i = 0; i < BRD_HIST_BINS; i++) total += s_hist[i];
	if (!total) return 0;
	half = (total + 1u) / 2u;
	total = 0;
	for (i = 0; i < BRD_HIST_BINS; i++) {
		total += s_hist[i];
		if (total >= half) return (u32)i * BRD_HIST_MS + BRD_HIST_MS / 2u;
	}
	return (BRD_HIST_BINS - 1u) * BRD_HIST_MS;
}

static void brd_capture_stats(u32 now, u16 missed)
{
	u32 elapsed = now - s_report_start;
	u32 max_ms = s_max_interval_ticks / FLIGHT_TICKS_PER_MS;

	s_rep.tick = now;
	s_rep.elapsed_ms = elapsed / FLIGHT_TICKS_PER_MS;
	s_rep.samples = s_samples;
	s_rep.hb = s_hb;
	s_rep.dups = s_dups;
	s_rep.rate_x100 = elapsed
		? (s_samples * 100000u) / (elapsed / FLIGHT_TICKS_PER_MS) : 0;
	s_rep.median_ms = brd_median_ms();
	s_rep.max_ms = max_ms;
	s_rep.not_ready = BaroMeasure_GetNotReadyCount();
	s_rep.read_fail = BaroMeasure_GetReadFailCount();
	s_rep.defer = BaroMeasure_GetDeferCount();
	s_rep.retry = BaroMeasure_GetRetrySuccessCount();
	s_rep.retry_exhaust = BaroMeasure_GetRetryExhaustedCount();
	s_rep.temp_updates = BaroMeasure_GetTempUpdateCount();
	s_rep.full_max_us = s_full_max_ticks / (CLOCK_SYS_CLOCK_HZ / 1000000u);
	s_rep.remain_min_us = s_remain_min_ticks / (CLOCK_SYS_CLOCK_HZ / 1000000u);
	s_rep.late_max_us = s_late_max_ticks / (CLOCK_SYS_CLOCK_HZ / 1000000u);
	s_rep.uart_max_us = s_uart_max_ticks / (CLOCK_SYS_CLOCK_HZ / 1000000u);
	s_rep.missed = missed;
	s_rep.over5 = s_over5;
	s_rep.flags = s_samples ? BRD_FLAG_SAMPLES : 0;
	if (!s_max_interval_ticks) s_rep.flags |= BRD_FLAG_CONT;
	if (s_over5) s_rep.flags |= BRD_FLAG_OVER5;
	BaroMeasure_GetConfigRegs(&s_rep.prs_cfg, &s_rep.tmp_cfg, &s_rep.meas_cfg);
	BaroMeasure_GetTiming(&s_rep.phase);
}

static u8 brd_send_br(void)
{
	char *p = brd_put_str(s_frame, "BR,");

	p = brd_put_hex32(p, s_rep.tick);
	*p++ = ',';
	p = brd_put_u32(p, ++s_seq);
	*p++ = ',';
	p = brd_put_u32(p, C_BARO_SAMPLE_HZ);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.elapsed_ms);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.samples);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.hb);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.rate_x100);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.median_ms);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.max_ms);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.dups);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.flags);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

static u8 brd_send_be(void)
{
	char *p = brd_put_str(s_frame, "BE,");

	p = brd_put_hex32(p, s_rep.tick);
	*p++ = ',';
	p = brd_put_u32(p, s_seq);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.not_ready);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.read_fail);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.defer);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.retry);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.retry_exhaust);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.temp_updates);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.flags);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

static u8 brd_send_bc(void)
{
	char *p = brd_put_str(s_frame, "BC,");

	p = brd_put_hex32(p, s_rep.tick);
	*p++ = ',';
	p = brd_put_u32(p, s_seq);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.prs_cfg);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.tmp_cfg);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.meas_cfg);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.full_max_us);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.remain_min_us);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.over5);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.missed);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.late_max_us);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.uart_max_us);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.flags);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

static u8 brd_send_bf(void)
{
	char *p = brd_put_str(s_frame, "BF,");

	p = brd_put_hex32(p, s_rep.tick);
	*p++ = ',';
	p = brd_put_u32(p, s_seq);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.phase.ready_max_us);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.phase.pressure_max_us);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.phase.temp_max_us);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.phase.compensate_max_us);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.uart_max_us);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.full_max_us);
	*p++ = ',';
	p = brd_put_u32(p, s_rep.flags);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

static void brd_try_send(void)
{
	u32 t0;
	u8 ok = 0;

	if (!uart_send_end) return;
	if (s_br_pending) {
		t0 = clock_time();
		ok = brd_send_br();
		if (ok) s_br_pending = 0;
	} else if (s_be_pending) {
		t0 = clock_time();
		ok = brd_send_be();
		if (ok) s_be_pending = 0;
	} else if (s_bc_pending) {
		t0 = clock_time();
		ok = brd_send_bc();
		if (ok) s_bc_pending = 0;
	} else if (s_bf_pending) {
		t0 = clock_time();
		ok = brd_send_bf();
		if (ok) s_bf_pending = 0;
	} else {
		return;
	}
	if (ok) {
		u32 dt = clock_time() - t0;
		if (dt > s_uart_max_ticks) s_uart_max_ticks = dt;
	} else {
		s_tx_drop++;
	}
}

void BaroRateDiag_Init(u32 now)
{
	s_inited = 1;
	s_report_start = now;
	s_last_tick = 0;
	s_last_seq = 0;
	s_have_last = 0;
	s_samples = 0;
	s_hb = 0;
	s_dups = 0;
	s_max_interval_ticks = 0;
	for (u8 i = 0; i < BRD_HIST_BINS; i++) s_hist[i] = 0;
	s_entry = now;
	s_planned = now;
	s_full_max_ticks = 0;
	s_remain_min_ticks = 0xFFFFFFFFu;
	s_late_max_ticks = 0;
	s_uart_max_ticks = 0;
	s_over5 = 0;
	s_seq = 0;
	s_tx_drop = 0;
	s_br_pending = 0;
	s_be_pending = 0;
	s_bc_pending = 0;
	s_bf_pending = 0;
	BaroAltitude_Init(&s_alt);
}

void BaroRateDiag_OnSample(u32 now, const BaroMeasureSample *sample)
{
	u32 interval;

	if (!s_inited || !sample) return;
	if (sample->sequence == s_last_seq) {
		s_dups++;
		return;
	}
	s_last_seq = sample->sequence;
	if (s_have_last) {
		interval = sample->tick - s_last_tick;
		if (interval > s_max_interval_ticks) s_max_interval_ticks = interval;
		{
			u32 ms = interval / FLIGHT_TICKS_PER_MS;
			u32 bin = ms / BRD_HIST_MS;
			if (bin >= BRD_HIST_BINS) bin = BRD_HIST_BINS - 1u;
			if (s_hist[bin] < 0xFFu) s_hist[bin]++;
		}
	}
	s_last_tick = sample->tick;
	s_have_last = 1;
	s_samples++;
	if (BaroAltitude_Update(&s_alt, sample, now, 1)) s_hb++;
}

void BaroRateDiag_Begin(u32 now, u32 planned_tick)
{
	s_entry = now;
	s_planned = planned_tick;
	if ((s32)(now - planned_tick) > (s32)s_late_max_ticks) {
		s_late_max_ticks = now - planned_tick;
	}
}

void BaroRateDiag_End(u32 now, u32 next_tick, u16 missed_ticks)
{
	u32 full;
	u32 remain;
	u32 late;
	u32 elapsed;

	if (!s_inited) return;
	full = now - s_entry;
	remain = (s32)(next_tick - now) > 0 ? (u32)(next_tick - now) : 0;
	late = (s32)(now - s_planned) > 0 ? (u32)(now - s_planned) : 0;

	if (full > s_full_max_ticks) s_full_max_ticks = full;
	if (remain < s_remain_min_ticks) s_remain_min_ticks = remain;
	if (late > s_late_max_ticks) s_late_max_ticks = late;
	if (full > 5u * FLIGHT_TICKS_PER_MS) s_over5++;

	elapsed = now - s_report_start;
	if (elapsed >= CLOCK_SYS_CLOCK_HZ) {
		brd_capture_stats(now, missed_ticks);
		s_br_pending = 1;
		s_be_pending = 1;
		s_bc_pending = 1;
		s_bf_pending = 1;
		s_report_start = now;
		s_samples = 0;
		s_hb = 0;
		s_dups = 0;
		s_max_interval_ticks = 0;
		for (u8 i = 0; i < BRD_HIST_BINS; i++) s_hist[i] = 0;
	}
	brd_try_send();
}

#endif /* C_BARO_RATE_DIAG */
