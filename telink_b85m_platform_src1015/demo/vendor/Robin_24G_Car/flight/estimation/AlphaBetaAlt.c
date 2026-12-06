#include "FlightConfig.h"
#include "AlphaBetaAlt.h"

#ifndef FLIGHT_HOST_TEST
extern unsigned long long mul32x32_64(unsigned int a, unsigned int b);
#endif

static u8  s_have_seq;
static u8  s_have_hb;
static u8  s_have_imu;
static u8  s_imu_ok;
static u8  s_ready;
static u8  s_zero_ready;
static u8  s_bias_ready;
static u8  s_expired;
static u8  s_still;
static u8  s_imu_gap;

static s32 s_zero_sum;
static s32 s_zero_pa;
static u32 s_zero_n;
static u32 s_reopen_n;

static s32 s_bias_sum;
static s32 s_b_fixed;
static s32 s_b_online;
static u32 s_bias_n;
static u32 s_bias_ticks;

static s32 s_h_fused;
static s32 s_h_out;
static s32 s_vz;
static s32 s_h_pred;
static s32 s_v_pred;
static s32 s_hb_mm;
static s32 s_residual_mm;
static s32 s_az_raw_q16;
static s32 s_az_used_q16;
static u8  s_az_valid;

static u32 s_last_hb_tick;
static u32 s_last_hb_seq;
static u32 s_last_imu_tick;
static u32 s_dt_baro;
static u32 s_dt_imu;
static u32 s_fusion_n;
static u32 s_stale_n;
static u32 s_duplicate_n;

static long long mul_s32_s64(s32 a, s32 b)
{
#ifdef FLIGHT_HOST_TEST
	return (long long)a * (long long)b;
#else
	unsigned long long p;
	u32 ua = a < 0 ? 0u - (u32)a : (u32)a;
	u32 ub = b < 0 ? 0u - (u32)b : (u32)b;
	p = mul32x32_64(ua, ub);
	return ((a < 0) != (b < 0)) ? -(long long)p : (long long)p;
#endif
}

static s32 div_s64_s32(long long num, s32 den)
{
	unsigned long long u, d, q = 0, r = 0;
	int neg = num < 0;
	int i;

	if (den == 0) return 0;
	u = neg ? (unsigned long long)(-num) : (unsigned long long)num;
	d = (unsigned long long)(den < 0 ? -den : den);
	for (i = 63; i >= 0; i--) {
		r = (r << 1) | ((u >> i) & 1u);
		if (r >= d) {
			r -= d;
			q |= 1ull << i;
		}
	}
	if ((num < 0) != (den < 0)) return -(s32)q;
	return (s32)q;
}

static u32 div_u64_u32(unsigned long long num, u32 den)
{
	u32 q = 0;
	unsigned long long r = 0;
	int i;

	if (!den) return 0;
	for (i = 63; i >= 0; i--) {
		r = (r << 1) | ((num >> i) & 1u);
		if (r >= (unsigned long long)den) {
			r -= (unsigned long long)den;
			q |= 1u << i;
		}
	}
	return q;
}

static s32 mm_to_q16(s32 mm)
{
	return (s32)div_s64_s32(mul_s32_s64(mm, 65536), 1000);
}

static s32 clamp_s32(s32 v, s32 lo, s32 hi)
{
	if (v < lo) return lo;
	if (v > hi) return hi;
	return v;
}

static u32 ticks_from_ms(u32 ms)
{
	return ms * (u32)(CLOCK_SYS_CLOCK_HZ / 1000u);
}

static u32 output_coef_q16(u32 dt_ticks)
{
	u32 tau_ms = C_AB_OUTPUT_TAU_MS;
	u32 tau_ticks;
	u32 den;
	u32 coef;

	if (!tau_ms) return 65536u;
	tau_ticks = ticks_from_ms(tau_ms);
	den = tau_ticks + dt_ticks / 2u;
	if (!den) return 0;
	/* 1-exp(-x) 用 x/(1+x/2) 近似；本板 x<0.01，误差远小于 1 mm。 */
	coef = div_u64_u32((unsigned long long)dt_ticks * 65536ull, den);
	if (coef > 65536u) coef = 65536u;
	return coef;
}

static s32 pressure_to_hb_mm(s32 pressure_01pa)
{
	s32 delta = pressure_01pa - s_zero_pa;
	s32 num = delta * 85;
	s32 rounded = num / 10;

	if (num % 10 >= 5) rounded++;
	else if (num % 10 <= -5) rounded--;
	return rounded;
}

static void reset_zero_window(void)
{
	if (!s_zero_ready && s_zero_n) s_reopen_n++;
	s_zero_sum = 0;
	s_zero_n = 0;
}

static void reset_bias_window(void)
{
	s_bias_sum = 0;
	s_bias_n = 0;
	s_bias_ticks = 0;
}

static void init_from_hb(s32 hb_mm)
{
	s32 h = mm_to_q16(hb_mm);

	s_h_fused = h;
	s_h_out = h;
	s_h_pred = h;
	s_vz = 0;
	s_v_pred = 0;
	s_residual_mm = 0;
	s_ready = 1;
	s_expired = 0;
}

void AlphaBetaAlt_Init(void)
{
	s_have_seq = 0;
	s_have_hb = 0;
	s_have_imu = 0;
	s_imu_ok = 0;
	s_ready = 0;
	s_zero_ready = 0;
	s_bias_ready = 0;
	s_expired = 0;
	s_still = 0;
	s_imu_gap = 0;
	s_zero_sum = 0;
	s_zero_pa = 0;
	s_zero_n = 0;
	s_reopen_n = 0;
	s_bias_sum = 0;
	s_b_fixed = 0;
	s_b_online = 0;
	s_bias_n = 0;
	s_bias_ticks = 0;
	s_h_fused = 0;
	s_h_out = 0;
	s_vz = 0;
	s_h_pred = 0;
	s_v_pred = 0;
	s_hb_mm = 0;
	s_residual_mm = 0;
	s_az_raw_q16 = 0;
	s_az_used_q16 = 0;
	s_az_valid = 0;
	s_last_hb_tick = 0;
	s_last_hb_seq = 0;
	s_last_imu_tick = 0;
	s_dt_baro = 0;
	s_dt_imu = 0;
	s_fusion_n = 0;
	s_stale_n = 0;
	s_duplicate_n = 0;
}

void AlphaBetaAlt_OnImu(u32 now, u32 tick, u32 dt_ticks, s32 az_raw_q16,
						u8 valid, u8 att_ready, u8 still)
{
	s_still = still;
	s_az_raw_q16 = az_raw_q16;
	s_az_used_q16 = 0;
	s_az_valid = 0;
	s_dt_imu = dt_ticks;
	s_last_imu_tick = tick;
	s_have_imu = 1;
	s_imu_ok = valid ? 1 : 0;

	// 未建立零点前移动：立即清空窗口，等重新静止后从 0 开始累计。
	if (!s_zero_ready && !still) reset_zero_window();

	if (!s_bias_ready) {
		if (!valid || !att_ready || !still
			|| dt_ticks == 0
			|| dt_ticks > ticks_from_ms(C_AB_AZ_GAP_MS)) {
			reset_bias_window();
		} else {
			s_bias_sum += az_raw_q16;
			s_bias_n++;
			s_bias_ticks += dt_ticks;
			if (s_bias_n >= C_AB_BIAS_MIN_SAMPLES
				&& s_bias_ticks >= ticks_from_ms(C_AB_BIAS_STILL_MS)) {
				s_b_fixed = s_bias_sum / (s32)s_bias_n;
				s_bias_ready = 1;
			}
		}
	}

	if (!valid || dt_ticks == 0 || dt_ticks > ticks_from_ms(C_AB_AZ_GAP_MS)) {
		s_imu_gap = 1;
		return;
	}
	s_imu_gap = 0;

	if (!s_ready && s_zero_ready && s_bias_ready && s_have_hb) {
		init_from_hb(s_hb_mm);
	}
	if (!s_ready) return;

	if (s_have_hb
		&& (u32)(now - s_last_hb_tick) > ticks_from_ms(C_AB_BARO_TIMEOUT_MS)) {
		s_expired = 1;
	}
	if (s_expired) return;

	{
		s32 az_scaled = div_s64_s32(
			mul_s32_s64(az_raw_q16, C_AB_AZ_SCALE_Q16), 65536);
		s32 a = az_scaled - s_b_fixed - s_b_online;
		s32 avg;

		s_az_used_q16 = a;
		s_az_valid = 1;
		s32 dh;
		s32 coef;
		s32 diff;

		// v_pred = vz + a·dt；dh = (vz+v_pred)/2·dt。
		s_v_pred = s_vz + div_s64_s32(mul_s32_s64(a, (s32)dt_ticks),
									 (s32)CLOCK_SYS_CLOCK_HZ);
		avg = s_vz + (s_v_pred - s_vz) / 2;
		dh = div_s64_s32(mul_s32_s64(avg, (s32)dt_ticks),
						 (s32)CLOCK_SYS_CLOCK_HZ);
		s_h_pred = s_h_fused + dh;

		// 输出高度先加本拍位移，再按 tau_out 跟踪内部预测高度。
		s_h_out += dh;
		coef = output_coef_q16(dt_ticks);
		diff = s_h_pred - s_h_out;
		s_h_out += div_s64_s32(mul_s32_s64(coef, diff), 65536);

		// 每个有效 IMU 拍都把预测状态写回；下一拍从本拍结果继续积分。
		// 新气压到来时，OnBaro 再基于这个预测状态做 α/β 校正。
		s_vz = s_v_pred;
		s_h_fused = s_h_pred;
	}
}

void AlphaBetaAlt_OnBaro(u32 now, u32 tick, u32 seq, s32 pressure_01pa,
						 u8 valid, u8 still)
{
	u32 dt_old;
	u32 age;

	if (!valid) return;
	if (s_have_seq
		&& (seq == s_last_hb_seq
			|| (s32)(tick - s_last_hb_tick) <= 0)) {
		s_duplicate_n++;
		return;
	}
	age = now - tick;
	if (age > ticks_from_ms(C_AB_BARO_TIMEOUT_MS)) {
		// 只把真正超过过期门限的样本记为过期；正常传输延迟仍按 tick 融合。
		s_stale_n++;
		return;
	}

	s_have_seq = 1;
	s_last_hb_seq = seq;
	dt_old = s_have_hb ? (tick - s_last_hb_tick) : 0;
	s_last_hb_tick = tick;

	if (!s_zero_ready) {
		if (!still) {
			reset_zero_window();
			return;
		}
		s_zero_sum += pressure_01pa;
		s_zero_n++;
		if (s_zero_n >= C_AB_ZERO_SAMPLES) {
			s_zero_pa = (s_zero_sum + (s32)(s_zero_n / 2u)) / (s32)s_zero_n;
			s_zero_ready = 1;
			s_zero_sum = 0;
		}
	}

	if (!s_zero_ready) return;

	s_hb_mm = pressure_to_hb_mm(pressure_01pa);
	s_have_hb = 1;
	s_dt_baro = dt_old;

	if (!s_ready) {
		if (s_bias_ready) init_from_hb(s_hb_mm);
		return;
	}

	if (s_expired) {
		// 过期恢复：沿用已建立零点，内部/输出高度对齐新 HB，垂速清零。
		init_from_hb(s_hb_mm);
		return;
	}

	if (!dt_old) return;

	{
		s32 hb_q16 = mm_to_q16(s_hb_mm);
		s32 r = hb_q16 - s_h_pred;
		s32 beta_term;
		s32 ki_term;

		s_residual_mm = s_hb_mm - (s32)div_s64_s32(mul_s32_s64(s_h_pred, 1000),
												   65536);
		s_h_fused = s_h_pred
			+ div_s64_s32(mul_s32_s64(C_AB_ALPHA_Q16, r), 65536);
		beta_term = div_s64_s32(mul_s32_s64(C_AB_BETA_Q16, r), 65536);
		beta_term = div_s64_s32(mul_s32_s64(beta_term, (s32)CLOCK_SYS_CLOCK_HZ),
								(s32)dt_old);
		s_vz = s_v_pred + beta_term;

		if (!C_AB_KI_Q16) {
			s_b_online = 0;
		} else if (dt_old >= (u32)(C_AB_DT_BARO_MIN_US
								   * (CLOCK_SYS_CLOCK_HZ / 1000000u))
				   && dt_old <= ticks_from_ms(C_AB_DT_BARO_MAX_MS)) {
			ki_term = div_s64_s32(mul_s32_s64(C_AB_KI_Q16, r), 65536);
			ki_term = div_s64_s32(mul_s32_s64(ki_term, (s32)dt_old),
								  (s32)CLOCK_SYS_CLOCK_HZ);
			s_b_online -= ki_term;
			s_b_online = clamp_s32(s_b_online,
								   -C_AB_BONLINE_LIMIT_Q16,
								   C_AB_BONLINE_LIMIT_Q16);
		}
		// tau_out=0 时输出高度不跟踪预测，而是直接等于融合高度。
		if (!C_AB_OUTPUT_TAU_MS) s_h_out = s_h_fused;
		s_fusion_n++;
	}
}

void AlphaBetaAlt_Get(u32 now, AlphaBetaAltOut *out)
{
	if (!out) return;

	if (s_ready && s_have_hb
		&& (u32)(now - s_last_hb_tick) > ticks_from_ms(C_AB_BARO_TIMEOUT_MS)) {
		s_expired = 1;
	}

	out->h_fused_q16 = s_h_fused;
	out->h_out_q16 = s_h_out;
	out->vz_q16 = s_vz;
	out->h_pred_q16 = s_h_pred;
	out->v_pred_q16 = s_v_pred;
	out->b_fixed_q16 = s_b_fixed;
	out->b_online_q16 = s_b_online;
	out->az_raw_q16 = s_az_raw_q16;
	out->az_used_q16 = s_az_used_q16;
	out->hb_mm = s_hb_mm;
	out->residual_mm = s_residual_mm;
	out->hb_tick = s_last_hb_tick;
	out->hb_seq = s_last_hb_seq;
	out->dt_baro_ticks = s_dt_baro;
	out->dt_imu_ticks = s_dt_imu;
	out->zero_n = s_zero_n;
	out->fusion_n = s_fusion_n;
	out->reopen_n = s_reopen_n;
	out->stale_n = s_stale_n;
	out->duplicate_n = s_duplicate_n;
	out->zero_ready = s_zero_ready;
	out->bias_ready = s_bias_ready;
	out->ready = s_ready;
	out->baro_expired = s_expired;
	out->hb_valid = s_have_hb;
	out->imu_gap = s_imu_gap;
	out->still = s_still;
	out->az_valid = s_az_valid;
	out->valid = (s_ready && !s_expired && s_have_imu && s_imu_ok
				  && (u32)(now - s_last_imu_tick)
					 <= ticks_from_ms(C_AB_AZ_GAP_MS)) ? 1 : 0;
}

#ifdef ALPHA_BETA_ALT_HOST_TEST
u32 AlphaBetaAlt_TestOutputCoef(u32 dt_ticks)
{
	return output_coef_q16(dt_ticks);
}
#endif
