#include "FlightConfig.h"

#if C_BARO64_K3_ANY
#include "Baro200Est.h"
#include "FlightTuning.h"
#include "Baro200Alpha.h"

#define B200_FLAG_ZERO     0x01u
#define B200_FLAG_VALID    0x02u
#define B200_FLAG_RECOVER  0x08u

static s32 s_alpha_h_q16;
static s32 s_alpha_v_q16;

static s32 s_h_q16;
static s32 s_prev_h_q16;
static s32 s_vz_q16;
static s32 s_h_rem;
static s32 s_vz_rem;
static s32 s_hb_q16;
static u8 s_have;

static u8 s_pending;
static u8 s_pend_valid;
static u8 s_pend_recovered;
static s32 s_pend_hb_q16;
static u32 s_pend_tick;
static u32 s_pend_seq;

static u32 s_last_sample_tick;
static u32 s_last_step_tick;
static u32 s_last_seq;
static u8 s_have_last;

/* Q16 由 tools/gen_baro200_alpha.py 从 FlightTuning.h 的 Hz 生成；
 * 逐拍/启动都只读整数，不引入软浮点。 */

/* 正负对称 Q16 一阶增量；余数留在 *rem。 */
static s32 q16_step(s32 diff, s32 alpha_q16, s32 *rem)
{
	u32 mag;
	u32 hi;
	u32 lo;
	u32 prod;
	u32 rem_mag;
	u32 step;
	u8 neg = diff < 0;

	mag = neg ? (u32)(-diff) : (u32)diff;
	hi = mag >> 16;
	lo = mag & 0xFFFFu;
	prod = hi * (u32)alpha_q16 + ((lo * (u32)alpha_q16) >> 16);
	rem_mag = (*rem < 0) ? (u32)(-*rem) : (u32)*rem;
	rem_mag += (lo * (u32)alpha_q16) & 0xFFFFu;
	prod += rem_mag >> 16;
	*rem = (s32)(rem_mag & 0xFFFFu);
	step = prod;
	if (neg) {
		*rem = -*rem;
		return -(s32)step;
	}
	return (s32)step;
}

/* Q16 高度差 / dt_ms → Q16 m/s；拆分避免乘法溢出。 */
static s32 q16_diff_to_vz(s32 diff, u32 dt_ms)
{
	u32 mag;
	u32 q;
	u32 r;
	u32 res;
	u8 neg = diff < 0;

	if (!dt_ms) return 0;
	mag = neg ? (u32)(-(diff + 1)) + 1u : (u32)diff;
	q = mag / dt_ms;
	r = mag % dt_ms;
	if (q > 2147483u) {
		return neg ? (-2147483647 - 1) : 2147483647;
	}
	res = q * 1000u + (r * 1000u + dt_ms / 2u) / dt_ms;
	if (res > 2147483647u) {
		return neg ? (-2147483647 - 1) : 2147483647;
	}
	return neg ? -(s32)res : (s32)res;
}

/* 一次高度和一次垂速推进；dt 是相邻控制拍的实际间隔。 */
static void b200_step_filters(u32 dt_ms)
{
	s32 raw_vz = q16_diff_to_vz(s_h_q16 - s_prev_h_q16, dt_ms);

	s_vz_q16 += q16_step(raw_vz - s_vz_q16, s_alpha_v_q16, &s_vz_rem);
	s_prev_h_q16 = s_h_q16;
}

static void b200_height_step(void)
{
	s_h_q16 += q16_step(s_hb_q16 - s_h_q16, s_alpha_h_q16, &s_h_rem);
}

static void b200_reset(void)
{
	s_h_q16 = 0;
	s_prev_h_q16 = 0;
	s_vz_q16 = 0;
	s_h_rem = 0;
	s_vz_rem = 0;
	s_have = 0;
}

void Baro200Est_Init(void)
{
	s_alpha_h_q16 = C_BARO64_K3_200_HEIGHT_ALPHA_Q16;
	s_alpha_v_q16 = C_BARO64_K3_200_VZ_ALPHA_Q16;
	b200_reset();
	s_hb_q16 = 0;
	s_pending = 0;
	s_pend_valid = 0;
	s_pend_recovered = 0;
	s_pend_hb_q16 = 0;
	s_pend_tick = 0;
	s_pend_seq = 0;
	s_last_sample_tick = 0;
	s_last_step_tick = 0;
	s_last_seq = 0;
	s_have_last = 0;
}

void Baro200Est_OnSample(u32 sample_tick, u32 seq, s32 hb_q16,
						 u8 est_flags)
{
	// 相同序号/tick 的重复样本不重复入队。
	if (s_have_last
		&& (seq == s_last_seq || sample_tick == s_last_sample_tick)) {
		return;
	}
	s_have_last = 1;
	s_last_seq = seq;
	s_last_sample_tick = sample_tick;
	s_pend_seq = seq;
	s_pend_tick = sample_tick;
	s_pend_hb_q16 = hb_q16;
	s_pend_valid = ((est_flags & (B200_FLAG_ZERO | B200_FLAG_VALID))
					== (B200_FLAG_ZERO | B200_FLAG_VALID)) ? 1u : 0u;
	s_pend_recovered = (est_flags & B200_FLAG_RECOVER) ? 1u : 0u;
	s_pending = 1;
}

void Baro200Est_Step(u32 now)
{
	u32 dt_ticks;
	u32 dt_ms;

	if (s_pending) {
		if (!s_pend_valid) {
			// 零点前/失效：输出清零，等待首个有效样本重新对齐。
			b200_reset();
			s_hb_q16 = s_pend_hb_q16;
			s_pending = 0;
			s_last_step_tick = now;
			return;
		}
		if (!s_have || s_pend_recovered) {
			// 首个有效样本/超时恢复：高度对齐 HB，垂速从零开始。
			s_hb_q16 = s_pend_hb_q16;
			s_h_q16 = s_pend_hb_q16;
			s_prev_h_q16 = s_pend_hb_q16;
			s_vz_q16 = 0;
			s_h_rem = 0;
			s_vz_rem = 0;
			s_have = 1;
			s_pending = 0;
			s_last_step_tick = now;
			return;
		}
		s_hb_q16 = s_pend_hb_q16;
		s_pending = 0;
	} else if (!s_have) {
		return;
	}

	// 相邻控制拍实际间隔；正常 5 ms，跳拍自动变长。
	dt_ticks = now - s_last_step_tick;
	dt_ms = (dt_ticks + FLIGHT_TICKS_PER_MS / 2u) / FLIGHT_TICKS_PER_MS;
	if (!dt_ms) dt_ms = 1u;

	// 先 10 Hz 高度，再用相邻拍差分进 3 Hz 垂速。
	b200_height_step();
	b200_step_filters(dt_ms);
	s_last_step_tick = now;
}

u8 Baro200Est_GetControl(u32 now, s32 *h_q16, s32 *vz_q16,
						 u32 *sample_tick)
{
	if (h_q16) *h_q16 = s_h_q16;
	if (vz_q16) *vz_q16 = s_vz_q16;
	if (sample_tick) *sample_tick = s_last_sample_tick;
	if (!s_have) return 0;
	return ((u32)(now - s_last_sample_tick)
			<= (u32)C_BARO_MAX_AGE_MS * FLIGHT_TICKS_PER_MS) ? 1u : 0u;
}

void Baro200Est_GetQ16(s32 *h_q16, s32 *vz_q16)
{
	if (h_q16) *h_q16 = s_h_q16;
	if (vz_q16) *vz_q16 = s_vz_q16;
}

void Baro200Est_GetAlphaQ16(s32 *height_alpha_q16,
							s32 *vz_alpha_q16)
{
	if (height_alpha_q16) *height_alpha_q16 = s_alpha_h_q16;
	if (vz_alpha_q16) *vz_alpha_q16 = s_alpha_v_q16;
}

#endif /* C_BARO64_K3_ANY */
