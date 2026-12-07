#include "FlightConfig.h"
#include "BaroVerticalEstimate.h"
#include "BaroFit.h"
#include "FlightTuning.h"
#include "BaroVerticalAlpha.h"

/* 与 BaroHb 相同的状态位；估计器只关心零点、有效和恢复。 */
#define BVE_FLAG_ZERO       0x01u
#define BVE_FLAG_VALID      0x02u
#define BVE_FLAG_RECOVER    0x08u

#define BVE_WINDOW          C_VERTICAL_VZ_WINDOW_POINTS
#define BVE_MAX_AGE_TICKS   ((u32)C_BARO_MAX_AGE_MS * FLIGHT_TICKS_PER_MS)

/* 150 点时斜率换算的余数乘 1200 仍可用无符号 32 位计算。 */
#if FLIGHT_LOOP_HZ != 200 || BVE_WINDOW < 2u || BVE_WINDOW > 150u
#error "垂向估计需要 200 Hz 控制拍和 2 至 150 点窗口"
#endif

static s16 s_height_ring[BVE_WINDOW];
static BaroFit s_fit;
static s32 s_origin_mm;
static u8 s_head;
static u8 s_count;

static s32 s_h_q16;
static s32 s_vz_q16;
static s32 s_h_rem;
static s32 s_hb_q16;
static u8 s_have;
static u8 s_pending;
static u8 s_sample_flags;
static u8 s_have_last;
static u32 s_last_sample_tick;
static u32 s_last_step_tick;
static u32 s_last_seq;

/* 沿构建期生成的 Q16 高度低通系数推进一步。 */
static void bve_height_step(void)
{
	const u32 alpha = C_VERTICAL_HEIGHT_ALPHA_Q16;
	s32 diff = s_hb_q16 - s_h_q16;
	u8 neg = diff < 0;
	u32 mag = neg ? (u32)(-(diff + 1)) + 1u : (u32)diff;
	u32 low_product = (mag & 0xFFFFu) * alpha;
	u32 rem = (u32)(s_h_rem < 0 ? -s_h_rem : s_h_rem)
		+ (low_product & 0xFFFFu);
	s32 step = (s32)((mag >> 16) * alpha + (low_product >> 16) + (rem >> 16));

	s_h_rem = (s32)(rem & 0xFFFFu);
	if (neg) s_h_rem = -s_h_rem;
	s_h_q16 += neg ? -step : step;
}

/* 清空拟合窗口和垂速状态；窗口中断或无效样本时调用。 */
static void bve_reset_fit(void)
{
	s_head = 0;
	s_count = 0;
	s_fit = (BaroFit){0};
	s_vz_q16 = 0;
}

static void bve_reset(void)
{
	s_h_q16 = 0;
	s_h_rem = 0;
	s_have = 0;
	bve_reset_fit();
}

/* 把当前 Q16 高度压入毫米滑动窗口，并按 5 ms 网格拟合斜率。 */
static void bve_push_height(void)
{
	s32 whole = s_h_q16 / 65536;
	s32 frac = s_h_q16 % 65536;
	s32 height_mm = whole * 1000
		+ (frac * 1000 + (frac < 0 ? -32768 : 32768)) / 65536;
	s32 sample = height_mm - s_origin_mm;

	if (!s_count || sample < -32768 || sample > 32767) {
		/* 超出相对毫米值的表示范围时，以当前高度重新开始窗口。 */
		bve_reset_fit();
		s_origin_mm = height_mm;
		sample = 0;
	}
	if (s_count == BVE_WINDOW) {
		BaroFit_Replace(&s_fit, BVE_WINDOW, s_height_ring[s_head], sample);
	} else {
		BaroFit_Append(&s_fit, s_count, sample);
		s_count++;
	}
	s_height_ring[s_head] = (s16)sample;
	if (++s_head == BVE_WINDOW) s_head = 0;

	if (s_count == BVE_WINDOW) {
		s32 mm_s = BaroFit_Slope(&s_fit, BVE_WINDOW, 1200u);
		s32 rem = mm_s % 1000;
		s_vz_q16 = (mm_s / 1000) * 65536
			+ (rem * 65536 + (rem < 0 ? -500 : 500)) / 1000;
	}
}

void BaroVerticalEstimate_Init(void)
{
	bve_reset();
	s_hb_q16 = 0;
	s_origin_mm = 0;
	s_pending = 0;
	s_sample_flags = 0;
	s_have_last = 0;
	s_last_sample_tick = 0;
	s_last_step_tick = 0;
	s_last_seq = 0;
}

void BaroVerticalEstimate_OnSample(u32 sample_tick, u32 seq, s32 hb_q16,
								   u8 hb_flags)
{
	if (s_have_last
		&& (seq == s_last_seq || sample_tick == s_last_sample_tick)) {
		return;
	}
	s_have_last = 1;
	s_last_seq = seq;
	s_last_sample_tick = sample_tick;
	s_hb_q16 = hb_q16;
	s_sample_flags = hb_flags;
	s_pending = 1;
}

void BaroVerticalEstimate_Step(u32 now)
{
	u8 align = 0;
	u32 dt;

	if (s_pending) {
		s_pending = 0;
		if ((s_sample_flags & (BVE_FLAG_ZERO | BVE_FLAG_VALID))
			!= (BVE_FLAG_ZERO | BVE_FLAG_VALID)) {
			bve_reset();
			return;
		}
		align = !s_have || (s_sample_flags & BVE_FLAG_RECOVER);
	}
	if ((u32)(now - s_last_sample_tick) > BVE_MAX_AGE_TICKS) {
		bve_reset();
		return;
	}
	if (align) {
		/* 首个有效样本和超时恢复都从当前 HB 开始重新收集。 */
		bve_reset_fit();
		s_h_q16 = s_hb_q16;
		s_h_rem = 0;
		s_have = 1;
	} else {
		if (!s_have) return;
		dt = now - s_last_step_tick;
		if (!dt) return;
		/* 跳拍打断拟合所需的 5 ms 网格，从当前拍重填窗口。 */
		if (dt < FLIGHT_PERIOD_TICKS / 2u
			|| dt > FLIGHT_PERIOD_TICKS + FLIGHT_PERIOD_TICKS / 2u) {
			bve_reset_fit();
		}
		bve_height_step();
	}
	bve_push_height();
	s_last_step_tick = now;
}

u8 BaroVerticalEstimate_GetControl(u32 now, s32 *h_q16, s32 *vz_q16,
								   u32 *sample_tick)
{
	if (h_q16) *h_q16 = s_h_q16;
	if (vz_q16) *vz_q16 = s_vz_q16;
	if (sample_tick) *sample_tick = s_last_sample_tick;
	return s_count == BVE_WINDOW
		&& (u32)(now - s_last_sample_tick) <= BVE_MAX_AGE_TICKS;
}

#ifdef FLIGHT_HOST_TEST
s32 BaroVerticalEstimate_GetHeightAlphaQ16(void)
{
	return C_VERTICAL_HEIGHT_ALPHA_Q16;
}
#endif
