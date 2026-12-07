#include "FlightConfig.h"

#if C_BARO64_BHL_DIAG || C_BARO64_BHL200_DIAG
#include "BaroBhlDiag.h"
#include "UserUart.h"

/*
 * 三路 Q16 alpha 放在 FlightTuning.h：
 *   64 Hz 版：C_BARO64_BHL_ALPHA5/10/20_Q16；
 *   200 Hz 版：C_BARO64_BHL200_ALPHA5/10/20_Q16。
 * 两版都用数字一阶低通 -3 dB 定义：
 *   w = 2*pi*fc/fs
 *   alpha = 1 - (2 - cos(w) - sqrt((2-cos(w))^2 - 1))
 * 64 Hz 版在每个压力样本上滤波；200 Hz 版在 200 Hz 控制拍里每
 * 5 ms 用最近 HB 推进一步，BHL 帧仍按压力样本发送。
 */
#if C_BARO64_BHL200_DIAG
#define BHL_ALPHA5   C_BARO64_BHL200_ALPHA5_Q16
#define BHL_ALPHA10  C_BARO64_BHL200_ALPHA10_Q16
#define BHL_ALPHA20  C_BARO64_BHL200_ALPHA20_Q16
#else
#define BHL_ALPHA5   C_BARO64_BHL_ALPHA5_Q16
#define BHL_ALPHA10  C_BARO64_BHL_ALPHA10_Q16
#define BHL_ALPHA20  C_BARO64_BHL_ALPHA20_Q16
#endif

#define BHL_FLAG_ZERO     0x01u
#define BHL_FLAG_VALID    0x02u
#define BHL_FLAG_RECOVER  0x08u

#define BHL_APPLY_INVALID 0u
#define BHL_APPLY_ALIGN   1u
#define BHL_APPLY_STEP    2u

static s32 s_hb_q16;
static s32 s_h5_q16;
static s32 s_h10_q16;
static s32 s_h20_q16;
static s32 s_rem5;
static s32 s_rem10;
static s32 s_rem20;
static u8 s_have;
static u8 s_have_last;
static u32 s_last_seq;
static u32 s_last_tick;
static u32 s_tx_drop;
static char s_frame[128];

#if C_BARO64_BHL200_DIAG
/* 200 Hz 版：压力样本先入队，等 200 Hz Step 首次推进后再发帧。 */
static u8 s_pending;
static u32 s_pend_seq;
static u32 s_pend_tick;
static s32 s_pend_pressure;
static s32 s_pend_hb_q16;
static u8 s_pend_valid;
static u8 s_pend_recovered;

/* 单份垂速状态：三路高度都更新，只对选中的那一路做差分。 */
static s32 s_vz_q16;
static s32 s_vz_rem;
static s32 s_prev_h_q16;
static u32 s_last_step_tick;

/* 垂速截止 Hz → τ(ms)，编译期折成整数；默认 0.07957747 Hz → 2000 ms。 */
#define BHL_VZ_TAU_MS \
	((s32)(1000.0f / (6.283185307f * C_BARO64_BHL200_VZ_FC_HZ) + 0.5f))
static const s32 s_vz_tau_ms = BHL_VZ_TAU_MS;
#endif

/* 与 Baro64Est 相同的正负对称 Q16 一阶增量，余数留在 *rem。
 * 用高低 16 位拆分乘法，避免引入 64 位乘除。 */
static s32 bhl_q16_step(s32 diff, s32 alpha_q16, s32 *rem)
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
	// lo*alpha 最大约 0xFFFF0000，仍在 u32 内。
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

static char *bhl_put_str(char *p, const char *s)
{
	while (*s) *p++ = *s++;
	return p;
}

static char *bhl_put_u32(char *p, u32 v)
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

static char *bhl_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return bhl_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return bhl_put_u32(p, (u32)v);
}

static char *bhl_put_hex32(char *p, u32 v)
{
	static const char hex[] = "0123456789ABCDEF";
	s8 i;

	for (i = 7; i >= 0; i--) *p++ = hex[(v >> (i * 4)) & 0x0Fu];
	return p;
}

/* Q16 米对称舍入成整 cm；先拆整数米和小数，避免 q16*100 溢出。 */
static s32 bhl_q16_to_cm(s32 q16)
{
	s32 whole = q16 / 65536;
	s32 frac = q16 % 65536;
	s32 frac_cm;

	if (frac < 0) {
		u32 mag = (u32)(-(frac + 1)) + 1u;

		frac_cm = -(s32)((mag * 100u + 32768u) / 65536u);
	} else {
		frac_cm = (s32)(((u32)frac * 100u + 32768u) / 65536u);
	}
	return whole * 100 + frac_cm;
}

/* BHL,seq,pressure_tick,p_01pa,hb_cm,h5_cm,h10_cm,h20_cm,
 *      [vz_cm_s,vz_ch,]valid,tx_drop（vz 仅 200 Hz 版） */
static void bhl_send(u32 seq, u32 sample_tick, s32 pressure_01pa, u8 valid)
{
	char *p = bhl_put_str(s_frame, "BHL,");

	p = bhl_put_u32(p, seq);
	*p++ = ',';
	p = bhl_put_hex32(p, sample_tick);
	*p++ = ',';
	p = bhl_put_s32(p, pressure_01pa);
	*p++ = ',';
	p = bhl_put_s32(p, bhl_q16_to_cm(s_hb_q16));
	*p++ = ',';
	p = bhl_put_s32(p, bhl_q16_to_cm(s_h5_q16));
	*p++ = ',';
	p = bhl_put_s32(p, bhl_q16_to_cm(s_h10_q16));
	*p++ = ',';
	p = bhl_put_s32(p, bhl_q16_to_cm(s_h20_q16));
	*p++ = ',';
#if C_BARO64_BHL200_DIAG
	// 200 Hz 版只输出选中通道的一份垂速和通道号。
	p = bhl_put_s32(p, bhl_q16_to_cm(s_vz_q16));
	*p++ = ',';
	p = bhl_put_u32(p, C_BARO64_BHL200_VZ_HEIGHT_CH);
	*p++ = ',';
#endif
	p = bhl_put_u32(p, valid);
	*p++ = ',';
	p = bhl_put_u32(p, s_tx_drop);
	*p++ = '\n';
	*p = 0;

	if (!UartTrySend((unsigned char *)s_frame,
					 (unsigned char)(p - s_frame))) {
		s_tx_drop++;
	}
}

/* 共用高度滤波入口：无效复位、首样本/恢复对齐，或推进一次三路滤波。
 * 返回 BHL_APPLY_INVALID/ALIGN/STEP，供 64 Hz 发帧和 200 Hz 垂速使用。 */
static u8 bhl_filter_apply(u8 valid, u8 recovered, s32 hb_q16)
{
	s_hb_q16 = hb_q16;

	if (!valid) {
		// 零点前或失效：三路保持无效输出，等首个有效样本统一初始化。
		s_h5_q16 = 0;
		s_h10_q16 = 0;
		s_h20_q16 = 0;
		s_rem5 = 0;
		s_rem10 = 0;
		s_rem20 = 0;
		s_have = 0;
		return BHL_APPLY_INVALID;
	}
	if (!s_have || recovered) {
		// 零点后首个有效样本/超时恢复：三路用同一 HB 对齐。
		s_h5_q16 = hb_q16;
		s_h10_q16 = hb_q16;
		s_h20_q16 = hb_q16;
		s_rem5 = 0;
		s_rem10 = 0;
		s_rem20 = 0;
		s_have = 1;
		return BHL_APPLY_ALIGN;
	}

	// Q16 系数和余数保持跨拍连续。
	s_h5_q16 += bhl_q16_step(hb_q16 - s_h5_q16, BHL_ALPHA5, &s_rem5);
	s_h10_q16 += bhl_q16_step(hb_q16 - s_h10_q16, BHL_ALPHA10, &s_rem10);
	s_h20_q16 += bhl_q16_step(hb_q16 - s_h20_q16, BHL_ALPHA20, &s_rem20);
	return BHL_APPLY_STEP;
}

#if C_BARO64_BHL200_DIAG
/* 选中参与差分的高度：0=5 Hz，1=10 Hz，2=20 Hz。 */
static s32 bhl_selected_h(void)
{
#if C_BARO64_BHL200_VZ_HEIGHT_CH == 0
	return s_h5_q16;
#elif C_BARO64_BHL200_VZ_HEIGHT_CH == 1
	return s_h10_q16;
#else
	return s_h20_q16;
#endif
}

/* 首样本/恢复/无效：高度对齐或清零后，垂速从零开始。 */
static void bhl_vz_reset(void)
{
	s_prev_h_q16 = bhl_selected_h();
	s_vz_q16 = 0;
	s_vz_rem = 0;
}

/* 200 Hz 每拍：选中高度差分 / 实际 dt → 唯一垂速低通。
 * α = dt/(τ+dt) 按实际 dt 生成 Q16，跳拍时自动变长。 */
static void bhl_vz_step(u32 dt_ms)
{
	s32 alpha_q16;
	s32 h_q16;
	s32 raw_q16;

	if (!dt_ms) dt_ms = 1;
	alpha_q16 = (s32)((dt_ms * 65536u)
					  / ((u32)s_vz_tau_ms + dt_ms));
	h_q16 = bhl_selected_h();
	raw_q16 = (h_q16 - s_prev_h_q16) * 1000 / (s32)dt_ms;
	s_vz_q16 += bhl_q16_step(raw_q16 - s_vz_q16, alpha_q16, &s_vz_rem);
	s_prev_h_q16 = h_q16;
}
#endif

void BaroBhlDiag_Init(void)
{
	s_hb_q16 = 0;
	s_h5_q16 = 0;
	s_h10_q16 = 0;
	s_h20_q16 = 0;
	s_rem5 = 0;
	s_rem10 = 0;
	s_rem20 = 0;
	s_have = 0;
	s_have_last = 0;
	s_last_seq = 0;
	s_last_tick = 0;
	s_tx_drop = 0;
#if C_BARO64_BHL200_DIAG
	s_pending = 0;
	s_pend_seq = 0;
	s_pend_tick = 0;
	s_pend_pressure = 0;
	s_pend_hb_q16 = 0;
	s_pend_valid = 0;
	s_pend_recovered = 0;
	s_vz_q16 = 0;
	s_vz_rem = 0;
	s_prev_h_q16 = 0;
	s_last_step_tick = 0;
#endif
}

void BaroBhlDiag_OnSample(u32 sample_tick, u32 seq, s32 pressure_01pa,
						  s32 hb_q16, u8 est_flags)
{
	u8 valid;
	u8 recovered;

	// 相同序号或 tick 的重复样本不重复更新、不重复发帧。
	if (s_have_last
		&& (seq == s_last_seq || sample_tick == s_last_tick)) {
		return;
	}
	s_have_last = 1;
	s_last_seq = seq;
	s_last_tick = sample_tick;

	// est_flags：bit0 零点已建立，bit1 有效，bit2 过期，bit3 恢复。
	valid = ((est_flags & (BHL_FLAG_ZERO | BHL_FLAG_VALID))
			 == (BHL_FLAG_ZERO | BHL_FLAG_VALID)) ? 1u : 0u;
	recovered = (est_flags & BHL_FLAG_RECOVER) ? 1u : 0u;
	s_hb_q16 = hb_q16;

#if C_BARO64_BHL200_DIAG
	// 200 Hz 版：只保存样本；等 200 Hz Step 首次推进/对齐后发帧。
	if (s_pending) s_tx_drop++;
	s_pend_seq = seq;
	s_pend_tick = sample_tick;
	s_pend_pressure = pressure_01pa;
	s_pend_hb_q16 = hb_q16;
	s_pend_valid = valid;
	s_pend_recovered = recovered;
	s_pending = 1;
#else
	bhl_filter_apply(valid, recovered, hb_q16);
	bhl_send(seq, sample_tick, pressure_01pa, valid);
#endif
}

void BaroBhlDiag_Step(u32 now)
{
#if C_BARO64_BHL200_DIAG
	u8 st;
	u32 dt_ticks;
	u32 dt_ms;

	if (s_pending) {
		// 新样本在本拍首次参与 200 Hz 滤波：三路高度推进一次，
		// 再对选中通道做差分/垂速低通，最后发该样本帧。
		st = bhl_filter_apply(s_pend_valid, s_pend_recovered,
							  s_pend_hb_q16);
		if (st == BHL_APPLY_STEP) {
			dt_ticks = now - s_last_step_tick;
			dt_ms = (dt_ticks + FLIGHT_TICKS_PER_MS / 2u)
					/ FLIGHT_TICKS_PER_MS;
			bhl_vz_step(dt_ms);
		} else {
			bhl_vz_reset();
		}
		bhl_send(s_pend_seq, s_pend_tick, s_pend_pressure,
				 st != BHL_APPLY_INVALID);
		s_pending = 0;
		s_last_step_tick = now;
		return;
	}
	if (!s_have) return;

	// 两帧之间保持最近 HB，每 5 ms（200 Hz）推进一步高度和垂速。
	dt_ticks = now - s_last_step_tick;
	dt_ms = (dt_ticks + FLIGHT_TICKS_PER_MS / 2u)
			/ FLIGHT_TICKS_PER_MS;
	bhl_filter_apply(1u, 0u, s_hb_q16);
	bhl_vz_step(dt_ms);
	s_last_step_tick = now;
#else
	(void)now;
#endif
}

void BaroBhlDiag_GetVzQ16(s32 *vz_q16, u8 *channel)
{
#if C_BARO64_BHL200_DIAG
	if (vz_q16) *vz_q16 = s_vz_q16;
	if (channel) *channel = (u8)C_BARO64_BHL200_VZ_HEIGHT_CH;
#else
	if (vz_q16) *vz_q16 = 0;
	if (channel) *channel = 0;
#endif
}

void BaroBhlDiag_GetQ16(s32 *hb_q16, s32 *h5_q16, s32 *h10_q16,
						s32 *h20_q16)
{
	if (hb_q16) *hb_q16 = s_hb_q16;
	if (h5_q16) *h5_q16 = s_h5_q16;
	if (h10_q16) *h10_q16 = s_h10_q16;
	if (h20_q16) *h20_q16 = s_h20_q16;
}

u32 BaroBhlDiag_GetTxDrop(void)
{
	return s_tx_drop;
}

#endif /* C_BARO64_BHL_DIAG || C_BARO64_BHL200_DIAG */
