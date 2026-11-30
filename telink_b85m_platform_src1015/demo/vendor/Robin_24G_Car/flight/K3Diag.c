#include "FlightConfig.h"
#if C_K3_DIAG
#include "K3Diag.h"
#include "K3Baro.h"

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
	for (int i = 0; i < 4; i++) g_k3_diag.actual_pwm[i] = 0;
	g_k3_diag.h_mm = 0;
	g_k3_diag.vz_mm_s = 0;
	g_k3_diag.stick_state = 0;
	g_k3_diag.target_vz_q16 = 0;
	g_k3_diag.target_h_q16 = 0;
	g_k3_diag.n = 0;
	g_k3_diag.sat_count = 0;
	g_k3_diag.enter_count = 0;
	g_k3_diag.exit_count = 0;
	g_k3_diag.selftest = 0;
	g_k3_diag.ring_head = 0;
	g_k3_diag.ring_count = 0;
	s_div = 0;
}

void K3Diag_Actual(u16 p0, u16 p1, u16 p2, u16 p3)
{
	g_k3_diag.actual_pwm[0] = p0;
	g_k3_diag.actual_pwm[1] = p1;
	g_k3_diag.actual_pwm[2] = p2;
	g_k3_diag.actual_pwm[3] = p3;
}

void K3Diag_Update(u32 now, const AltHold *a,
				   s32 trim, s32 base_thr, s32 req_thr, s32 out_thr,
				   u16 base_pwm, u16 req_pwm,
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
	g_k3_diag.h_mm = (s16)h_mm;
	g_k3_diag.vz_mm_s = (s16)vz_mm_s;
	g_k3_diag.stick_state = a->stick_state;
	g_k3_diag.target_vz_q16 = a->target_vz_q16;
	g_k3_diag.target_h_q16 = a->target_h_q16;
	g_k3_diag.enter_count = a->enter_count;
	g_k3_diag.exit_count = a->exit_count;
	g_k3_diag.selftest = K3Baro_SelfTest();
	if (a->mode == ALT_HOLD_ACTIVE) {
		g_k3_diag.n++;
		// 串级候选按实际请求 PWM 边界统计；trim 超过 ±40 本身不算饱和。
		if (req_pwm <= 60 || req_pwm >= 330)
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
