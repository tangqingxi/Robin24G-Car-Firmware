#include "FlightConfig.h"
#if !C_STATE_STATS && !C_K3_DIAG && !C_AUTO_ALT
#include "AzDiag.h"

AzDiag g_az_diag;
static u32 s_start[AZ_DIAG_SEGMENTS];
static u8 s_waiting[AZ_DIAG_SEGMENTS];
static u8 s_done[AZ_DIAG_SEGMENTS];

static s16 clamp16(s32 v)
{
	if (v > 32767) return 32767;
	if (v < -32768) return -32768;
	return (s16)v;
}

void AzDiag_Init(void)
{
	u32 i, j;
	g_az_diag.magic = 0x415A4434u; // "AZD4"
	g_az_diag.wait_ticks = AZ_DIAG_WAIT_TICKS;
	g_az_diag.sample_ticks = AZ_DIAG_SEG_TICKS;
	for (i = 0; i < AZ_DIAG_SEGMENTS; i++) {
		g_az_diag.seg[i].n = 0;
		s_start[i] = 0;
		s_waiting[i] = 0;
		s_done[i] = 0;
		for (j = 0; j < AZ_DIAG_CHANNELS; j++) {
			g_az_diag.seg[i].sum[j] = 0;
			g_az_diag.seg[i].min[j] = 0;
			g_az_diag.seg[i].max[j] = 0;
		}
		g_az_diag.seg[i].pwm_min = 0;
		g_az_diag.seg[i].pwm_max = 0;
	}
}

void AzDiag_Sample(const AzDiagSample *s)
{
	u8 seg;
	u32 j;
	s32 x[AZ_DIAG_CHANNELS];
	AzDiagSeg *st;
	u32 elapsed;

	if (!s->valid || !s->bias_ready) return;
	if (s->estop_seen && !s->armed && s->pwm_max == 0) seg = 2;
	else if (!s->armed && !s->estop_seen && s->pwm_max == 0) seg = 0;
	else if (s->armed && s->pwm_max > 0) seg = 1;
	else return;

	if (s_done[seg]) return;
	if (!s_waiting[seg]) {
		s_waiting[seg] = 1;
		s_start[seg] = s->now;
	}
	elapsed = (u32)(s->now - s_start[seg]);
	if (seg != 0 && elapsed < AZ_DIAG_WAIT_TICKS) return;
	if (elapsed >= AZ_DIAG_WAIT_TICKS + AZ_DIAG_SEG_TICKS) {
		s_done[seg] = 1;
		return;
	}

	x[0] = s->raw_z_lsb;
	x[1] = s->pre_lpf_z_mg;
	x[2] = s->post_lpf_z_mg;
	x[3] = s->az_debias_mm_s2;
	st = &g_az_diag.seg[seg];
	if (st->n == 0) {
		for (j = 0; j < AZ_DIAG_CHANNELS; j++) {
			st->min[j] = clamp16(x[j]);
			st->max[j] = clamp16(x[j]);
		}
		st->pwm_min = s->pwm_min;
		st->pwm_max = s->pwm_max;
	} else {
		for (j = 0; j < AZ_DIAG_CHANNELS; j++) {
			s16 v = clamp16(x[j]);
			if (v < st->min[j]) st->min[j] = v;
			if (v > st->max[j]) st->max[j] = v;
		}
		if (s->pwm_min < st->pwm_min) st->pwm_min = s->pwm_min;
		if (s->pwm_max > st->pwm_max) st->pwm_max = s->pwm_max;
	}
	for (j = 0; j < AZ_DIAG_CHANNELS; j++)
		st->sum[j] += clamp16(x[j]);
	st->n++;
}
#endif
