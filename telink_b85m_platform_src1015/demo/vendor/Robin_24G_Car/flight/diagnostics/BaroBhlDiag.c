#include "FlightConfig.h"

#if C_BARO64_BHL_DIAG
#include "BaroBhlDiag.h"
#include "UserUart.h"

/*
 * 标称 fs=64 Hz，数字一阶低通 -3 dB 点：
 *   |H(e^jw)| = alpha / |1-(1-alpha)e^-jw| = 1/sqrt(2)
 *   w = 2*pi*fc/fs
 *   b = 2 - cos(w) - sqrt((2-cos(w))^2 - 1)
 *   alpha = 1 - b
 * 以下 Q16 值由该式预计算并四舍五入：
 *   5 Hz -> 25036，10 Hz -> 39182，20 Hz -> 51118。
 * 20 Hz 距 64 Hz 奈奎斯特较近，不能用低频模拟近似。
 */
#define BHL_ALPHA5_Q16    25036
#define BHL_ALPHA10_Q16   39182
#define BHL_ALPHA20_Q16   51118

#define BHL_FLAG_ZERO     0x01u
#define BHL_FLAG_VALID    0x02u
#define BHL_FLAG_RECOVER  0x08u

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

/* BHL,seq,pressure_tick,p_01pa,hb_cm,h5_cm,h10_cm,h20_cm,valid,tx_drop */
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

	if (!valid) {
		// 零点前或失效：三路保持无效输出，等首个有效样本统一初始化。
		s_h5_q16 = 0;
		s_h10_q16 = 0;
		s_h20_q16 = 0;
		s_rem5 = 0;
		s_rem10 = 0;
		s_rem20 = 0;
		s_have = 0;
	} else if (!s_have || recovered) {
		// 零点后首个有效样本/超时恢复：三路用同一 HB 对齐。
		s_h5_q16 = hb_q16;
		s_h10_q16 = hb_q16;
		s_h20_q16 = hb_q16;
		s_rem5 = 0;
		s_rem10 = 0;
		s_rem20 = 0;
		s_have = 1;
	} else {
		// 每个新压力样本更新一次；Q16 系数和余数保持跨拍连续。
		s_h5_q16 += bhl_q16_step(hb_q16 - s_h5_q16,
								 BHL_ALPHA5_Q16, &s_rem5);
		s_h10_q16 += bhl_q16_step(hb_q16 - s_h10_q16,
								  BHL_ALPHA10_Q16, &s_rem10);
		s_h20_q16 += bhl_q16_step(hb_q16 - s_h20_q16,
								  BHL_ALPHA20_Q16, &s_rem20);
	}

	bhl_send(seq, sample_tick, pressure_01pa, valid);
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

#endif /* C_BARO64_BHL_DIAG */
