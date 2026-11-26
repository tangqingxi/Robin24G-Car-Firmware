#include "AzDiag.h"

AzDiag g_az_diag;
static u32 s_start[AZ_DIAG_SEGMENTS];
static u8 s_active[AZ_DIAG_SEGMENTS];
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
	g_az_diag.magic = 0x415A4433u; // "AZD3"
	g_az_diag.sample_ticks = AZ_DIAG_SEG_TICKS;
	for (i = 0; i < AZ_DIAG_SEGMENTS; i++) {
		g_az_diag.seg[i].n = 0;
		s_start[i] = 0;
		s_active[i] = 0;
		s_done[i] = 0;
		for (j = 0; j < AZ_DIAG_CHANNELS; j++) {
			g_az_diag.seg[i].sum[j] = 0;
			g_az_diag.seg[i].min[j] = 0;
			g_az_diag.seg[i].max[j] = 0;
		}
	}
}

void AzDiag_Sample(u32 now, u8 armed, u8 estop_seen, u8 bias_ready,
				   s32 throttle, u8 pwm_on, const s32 acc_mg[3], const s32 q[4],
				   s32 az_mm_s2, s32 az_debias_mm_s2)
{
	u8 seg;
	u32 j;
	s32 x[AZ_DIAG_CHANNELS];
	AzDiagSeg *s;

	if (!bias_ready) return;
	if (estop_seen && !armed && !pwm_on) seg = 2;
	else if (!armed && !estop_seen) seg = 0;
	else if (armed && pwm_on && throttle <= 300) seg = 1;
	else return;

	if (s_done[seg]) return;
	if (!s_active[seg]) {
		s_active[seg] = 1;
		s_start[seg] = now;
	} else if ((u32)(now - s_start[seg]) >= AZ_DIAG_SEG_TICKS) {
		s_done[seg] = 1;
		return;
	}

	x[0] = acc_mg[0]; x[1] = acc_mg[1]; x[2] = acc_mg[2];
	x[3] = q[0]; x[4] = q[1]; x[5] = q[2]; x[6] = q[3];
	x[7] = az_mm_s2; x[8] = az_debias_mm_s2;
	s = &g_az_diag.seg[seg];
	for (j = 0; j < AZ_DIAG_CHANNELS; j++) {
		s16 v = clamp16(x[j]);
		if (s->n == 0) {
			s->min[j] = v;
			s->max[j] = v;
		} else {
			if (v < s->min[j]) s->min[j] = v;
			if (v > s->max[j]) s->max[j] = v;
		}
		s->sum[j] += v;
	}
	if (s->n < 0xFFFFFFFFu) s->n++;
}
