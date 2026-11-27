#include "FlightConfig.h"
#if C_K3_DIAG
#include "K3Diag.h"

K3Diag g_k3_diag;
static u32 s_div;

void K3Diag_Init(void)
{
	g_k3_diag.magic = 0x4B334431u; // "K3D1"
	g_k3_diag.mode = 0;
	g_k3_diag.exit_reason = 0;
	g_k3_diag.reject_reason = 0;
	g_k3_diag.alt_valid = 0;
	g_k3_diag.trim = 0;
	g_k3_diag.base_thr = 0;
	g_k3_diag.req_thr = 0;
	g_k3_diag.out_thr = 0;
	g_k3_diag.base_pwm = 0;
	g_k3_diag.req_pwm = 0;
	g_k3_diag.actual_pwm = 0;
	g_k3_diag.h_mm = 0;
	g_k3_diag.vz_mm_s = 0;
	g_k3_diag.n = 0;
	g_k3_diag.sat_count = 0;
	g_k3_diag.enter_count = 0;
	g_k3_diag.exit_count = 0;
	g_k3_diag.ring_head = 0;
	g_k3_diag.ring_count = 0;
	s_div = 0;
}

void K3Diag_Update(u32 now, const AltHold *a,
				   s32 trim, s32 base_thr, s32 req_thr, s32 out_thr,
				   u16 base_pwm, u16 req_pwm, u16 actual_pwm,
				   s32 h_mm, s32 vz_mm_s, u8 alt_valid, u8 armed)
{
	g_k3_diag.mode = a->mode;
	g_k3_diag.exit_reason = a->exit_reason;
	g_k3_diag.reject_reason = a->reject_reason;
	g_k3_diag.alt_valid = alt_valid;
	g_k3_diag.trim = trim;
	g_k3_diag.base_thr = base_thr;
	g_k3_diag.req_thr = req_thr;
	g_k3_diag.out_thr = out_thr;
	g_k3_diag.base_pwm = base_pwm;
	g_k3_diag.req_pwm = req_pwm;
	g_k3_diag.actual_pwm = actual_pwm;
	g_k3_diag.h_mm = (s16)h_mm;
	g_k3_diag.vz_mm_s = (s16)vz_mm_s;
	g_k3_diag.enter_count = a->enter_count;
	g_k3_diag.exit_count = a->exit_count;
	if (a->mode == ALT_HOLD_ACTIVE) {
		g_k3_diag.n++;
		if (trim >= ALT_HOLD_TRIM_LIMIT || trim <= -ALT_HOLD_TRIM_LIMIT)
			g_k3_diag.sat_count++;
	}
	if (!armed) return;
	if (++s_div < 40u) return; // 200 Hz / 40 = 5 Hz
	s_div = 0;
	{
		u16 h = g_k3_diag.ring_head;
		g_k3_diag.ring[h].tick = now;
		g_k3_diag.ring[h].h_mm = (s16)h_mm;
		g_k3_diag.ring[h].vz_mm_s = (s16)vz_mm_s;
		g_k3_diag.ring[h].trim = (s16)trim;
		g_k3_diag.ring[h].req_pwm = (s16)req_pwm;
		g_k3_diag.ring_head = (u16)((h + 1u) % K3_DIAG_RING);
		if (g_k3_diag.ring_count < K3_DIAG_RING) g_k3_diag.ring_count++;
	}
}
#endif
