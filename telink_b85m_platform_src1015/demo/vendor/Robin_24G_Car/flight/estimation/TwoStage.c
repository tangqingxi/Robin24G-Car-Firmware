#include "FlightConfig.h"
// 两级互补滤波只服务于需要旧 TwoStage 对照的构建；高度台架已撤掉该对照。
#if C_TWO_STAGE_DIAG
#include "TwoStage.h"
#include "K3Baro.h"

#ifndef FLIGHT_HOST_TEST
extern unsigned long long mul32x32_64(unsigned int a, unsigned int b);
#endif

TwoStageDiag g_two_stage;
static s32 s_last_az_q16;
static u32 s_last_az_tick;
static u32 s_last_hb_tick;
static u32 s_last_seq;
static u8 s_have_az;
static u8 s_have_hb;
static u8 s_have_seq;

#define TWO_STAGE_AZ_GAP_TICKS \
	((u32)C_TWO_STAGE_AZ_GAP_MS * (CLOCK_SYS_CLOCK_HZ / 1000u))
#define TWO_STAGE_VZ_LIMIT_Q16 C_TWO_STAGE_VZ_LIMIT_Q16

static long long mul_s32_s64(s32 a, s32 b)
{
#ifdef FLIGHT_HOST_TEST
	return (long long)a * b;
#else
	unsigned long long p = mul32x32_64(a < 0 ? 0u - (u32)a : (u32)a,
										b < 0 ? 0u - (u32)b : (u32)b);
	return ((a < 0) != (b < 0)) ? -(long long)p : (long long)p;
#endif
}

static s32 div_s64_u32(long long num, u32 den)
{
	int neg = num < 0;
	unsigned long long u = neg ? (unsigned long long)(-num) : (unsigned long long)num;
	u32 r = (u32)(u >> 32);
	u32 bits = (u32)u;
	u32 q = 0;
	int i;

	// 积分间隔至多 100 ms，乘积高位小于除数，商只需计算低 32 位。
	for (i = 0; i < 32; i++) {
		r = (r << 1) | (bits >> 31);
		bits <<= 1;
		q <<= 1;
		if (r >= den) {
			r -= den;
			q |= 1u;
		}
	}
	return neg ? -(s32)q : (s32)q;
}

static void expire_hb(u32 tick)
{
	if (s_have_hb && tick - s_last_hb_tick > K3_BARO_MAX_AGE_TICKS) {
		s_have_hb = 0;
		g_two_stage.valid = 0;
		g_two_stage.hb_valid = 0;
		g_two_stage.vz_q16 = 0;
		g_two_stage.pure_vz_q16 = 0;
		g_two_stage.expired_count++;
	}
}

// 按上一拍 AZ 推进，插入的气压校正把积分区间分成两段。
static void predict_to(u32 tick)
{
	u32 dt = tick - g_two_stage.tick;
	s32 vz = g_two_stage.vz_q16;

	if (s_have_hb && s_have_az && dt && tick - s_last_az_tick <= TWO_STAGE_AZ_GAP_TICKS) {
		// 只在公共预测入口缩放 AZ 速度增量。
		s32 az_eff = s_last_az_q16 / C_TWO_STAGE_AZ_DIV;
		s32 dv = div_s64_u32(mul_s32_s64(az_eff, (s32)dt), 24000000u);
		s32 dh = div_s64_u32(mul_s32_s64(vz + vz + dv, (s32)dt), 48000000u);
		g_two_stage.h_q16 += dh;
		g_two_stage.vz_q16 = vz + dv;
	}
	g_two_stage.tick = tick;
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
}

void TwoStage_Az(s32 az_q16, u32 tick, u16 base_pwm, u8 motor_on)
{
	s32 vz;

	if ((s_have_az || s_have_seq) && (s32)(tick - g_two_stage.tick) < 0) return;
	if (s_have_az && tick == s_last_az_tick) return;
	if (s_have_az && tick - s_last_az_tick > TWO_STAGE_AZ_GAP_TICKS) {
		g_two_stage.gap_count++;
	}
	expire_hb(tick);
	predict_to(tick);
	s_have_az = 1;
	s_last_az_tick = tick;
	s_last_az_q16 = az_q16;
	g_two_stage.base_pwm = base_pwm;
	g_two_stage.motor_on = motor_on;
	vz = g_two_stage.vz_q16;
	g_two_stage.n++;
	if (vz > g_two_stage.peak_vz_q16) g_two_stage.peak_vz_q16 = vz;
	if (vz < -g_two_stage.peak_vz_q16) g_two_stage.peak_vz_q16 = -vz;
	if (vz > TWO_STAGE_VZ_LIMIT_Q16 || vz < -TWO_STAGE_VZ_LIMIT_Q16) g_two_stage.over04++;
}

void TwoStage_Hb(s32 hb_q16, u32 seq, u32 tick)
{
	s32 bh, bv;
	u8 ok;
	u32 now = tick;

	if (s_have_seq && seq == s_last_seq) { g_two_stage.duplicate++; return; }
	if ((s_have_az || s_have_seq) && (s32)(tick - g_two_stage.tick) < 0) {
		// 迟到的气压样本在当前状态上校正，时间轴保持向前。
		now = g_two_stage.tick;
		g_two_stage.late_hb++;
	}
	expire_hb(now);
	if (now - tick > K3_BARO_MAX_AGE_TICKS) return;
	predict_to(now);
	s_have_seq = 1;
	s_last_seq = seq;
	K3Baro_Get(now, &bh, &bv, &ok);
	g_two_stage.pure_h_q16 = bh;
	g_two_stage.pure_vz_q16 = bv;
	if (!s_have_hb) {
		// 首条气压和过期恢复时，用新气压高度建立参考并清零垂速。
		g_two_stage.h_q16 = hb_q16;
		g_two_stage.vz_q16 = 0;
		g_two_stage.h_pred_q16 = hb_q16;
		g_two_stage.vz_pred_q16 = 0;
		s_have_hb = 1;
	} else {
		s32 h = g_two_stage.h_q16;
		s32 vz = g_two_stage.vz_q16;
		g_two_stage.h_pred_q16 = h;
		g_two_stage.vz_pred_q16 = vz;
		g_two_stage.h_q16 = h / C_TWO_STAGE_H_WEIGHT_DIV
			+ (hb_q16 - hb_q16 / C_TWO_STAGE_H_WEIGHT_DIV);
		if (ok) g_two_stage.vz_q16 = vz / C_TWO_STAGE_H_WEIGHT_DIV
			+ (bv - bv / C_TWO_STAGE_H_WEIGHT_DIV);
		g_two_stage.hb_count++;
	}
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
