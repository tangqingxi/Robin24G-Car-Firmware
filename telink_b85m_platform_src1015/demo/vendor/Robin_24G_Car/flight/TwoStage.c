#include "FlightConfig.h"
#if C_TWO_STAGE_DIAG
#include "TwoStage.h"
#include "K3Baro.h"

#ifndef FLIGHT_HOST_TEST
extern unsigned long long mul32x32_64(unsigned int a, unsigned int b);
#endif

TwoStageDiag g_two_stage;
static s32 s_last_az_q16;
static u32 s_last_tick;
static u32 s_last_hb_tick;
static u32 s_last_seq;
static u8 s_have_az;
static u8 s_have_hb;
static u8 s_have_seq;
static u8 s_expired;

static long long mul_s32_s64(s32 a, s32 b)
{
#ifdef FLIGHT_HOST_TEST
	return (long long)a * b;
#else
	unsigned long long p = mul32x32_64(a < 0 ? (u32)-a : (u32)a,
										b < 0 ? (u32)-b : (u32)b);
	return ((a < 0) != (b < 0)) ? -(long long)p : (long long)p;
#endif
}

static s32 div_s64_s32(long long num, s32 den)
{
	unsigned long long u, d, q = 0, r = 0;
	int neg = num < 0;
	if (!den) return 0;
	u = neg ? (unsigned long long)(-num) : (unsigned long long)num;
	d = (unsigned long long)den;
	for (int i = 63; i >= 0; i--) {
		r = (r << 1) | ((u >> i) & 1u);
		if (r >= d) { r -= d; q |= 1ull << i; }
	}
	return neg ? -(s32)q : (s32)q;
}

// 用上一拍 AZ 推进到目标 tick，返回位移。
static void predict_to(u32 tick, s32 az_q16, s32 *h, s32 *vz)
{
	u32 dt;
	s32 dv, ah, dh;
	if (!s_have_az) return;
	dt = tick - s_last_tick;
	if (dt == 0) return; // 同 tick 不积分，也不计缺口
	if (dt > 2400000u) { // >100 ms 才按缺口处理
		g_two_stage.gap_count++;
		s_last_tick = tick;
		return;
	}
	dv = div_s64_s32(mul_s32_s64(az_q16, (s32)dt), 24000000);
	ah = *vz + dv;
	dh = div_s64_s32(mul_s32_s64(*vz + ah, (s32)dt), 48000000);
	*h += dh;
	*vz = ah;
	s_last_tick = tick;
}

void TwoStage_Init(void)
{
	g_two_stage.magic = 0x32535447u; // "2STG"
	g_two_stage.tick = 0;
	g_two_stage.h_q16 = 0;
	g_two_stage.vz_q16 = 0;
	g_two_stage.h_pred_q16 = 0;
	g_two_stage.vz_pred_q16 = 0;
	g_two_stage.pure_h_q16 = 0;
	g_two_stage.pure_vz_q16 = 0;
	g_two_stage.peak_vz_q16 = 0;
	g_two_stage.n = 0;
	g_two_stage.over04 = 0;
	g_two_stage.hb_count = 0;
	g_two_stage.late_hb = 0;
	g_two_stage.gap_count = 0;
	g_two_stage.expired_count = 0;
	g_two_stage.duplicate = 0;
	g_two_stage.valid = 0;
	g_two_stage.hb_valid = 0;
	g_two_stage.base_pwm = 0;
	g_two_stage.motor_on = 0;
	s_have_az = 0;
	s_have_hb = 0;
	s_have_seq = 0;
	s_expired = 0;
}

void TwoStage_Az(s32 az_q16, u32 tick, u16 base_pwm, u8 motor_on)
{
	s32 h = g_two_stage.h_q16;
	s32 vz = g_two_stage.vz_q16;
	if (!s_have_az) {
		s_last_az_q16 = az_q16;
		s_last_tick = tick;
		s_have_az = 1;
		g_two_stage.base_pwm = base_pwm;
		g_two_stage.motor_on = motor_on;
		return;
	}
	predict_to(tick, s_last_az_q16, &h, &vz);
	s_last_az_q16 = az_q16;
	g_two_stage.h_q16 = h;
	g_two_stage.vz_q16 = vz;
	g_two_stage.tick = tick;
	g_two_stage.base_pwm = base_pwm;
	g_two_stage.motor_on = motor_on;
	if (s_have_hb && (u32)(tick - s_last_hb_tick) > 2500u * 24000u) {
		g_two_stage.valid = 0;
		g_two_stage.hb_valid = 0;
		s_have_hb = 0;
		vz = 0;
		if (!s_expired) { g_two_stage.expired_count++; s_expired = 1; }
	}
	g_two_stage.n++;
	if (vz > g_two_stage.peak_vz_q16) g_two_stage.peak_vz_q16 = vz;
	if (vz < -g_two_stage.peak_vz_q16) g_two_stage.peak_vz_q16 = -vz;
	if (vz > 26214 || vz < -26214) g_two_stage.over04++;
}

void TwoStage_Hb(s32 hb_q16, u32 seq, u32 tick)
{
	s32 h = g_two_stage.h_q16;
	s32 vz = g_two_stage.vz_q16;
	s32 bh, bv;
	u8 ok;
	u8 late = 0;
	if (s_have_seq && seq == s_last_seq) { g_two_stage.duplicate++; return; }
	s_have_seq = 1;
	s_last_seq = seq;
	if (s_expired) {
		s_have_hb = 0;
		g_two_stage.hb_valid = 0;
		g_two_stage.valid = 0;
		s_expired = 0;
		vz = 0;
	}
	if (s_have_az && (s32)(tick - s_last_tick) < 0) {
		late = 1;
		g_two_stage.late_hb++;
	} else if (s_have_az) {
		predict_to(tick, s_last_az_q16, &h, &vz);
	}
	K3Baro_Get(tick, &bh, &bv, &ok);
	g_two_stage.pure_h_q16 = bh;
	g_two_stage.pure_vz_q16 = bv;
	if (!s_have_hb) {
		// 第一条有效 HB 只初始化高度和垂速。
		h = hb_q16;
		vz = 0;
		s_have_hb = 1;
	} else if (ok) {
		g_two_stage.h_pred_q16 = h;
		g_two_stage.vz_pred_q16 = vz;
		vz = vz / 20 + (bv * 19) / 20;
		h = h / 20 + (hb_q16 * 19) / 20;
		g_two_stage.hb_count++;
	}
	g_two_stage.h_q16 = h;
	g_two_stage.vz_q16 = vz;
	// 迟到 HB 不把对外时间戳拉回。
	g_two_stage.tick = late ? s_last_tick : tick;
	if (!late) s_last_tick = tick;
	s_last_hb_tick = tick;
	g_two_stage.valid = ok;
	g_two_stage.hb_valid = ok;
}

void TwoStage_Get(s32 *h_q16, s32 *vz_q16, u8 *valid)
{
	*h_q16 = g_two_stage.h_q16;
	*vz_q16 = g_two_stage.vz_q16;
	*valid = g_two_stage.valid;
}
#endif
