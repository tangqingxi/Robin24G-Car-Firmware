#include "FlightConfig.h"
// K3 8 点气压斜率只服务于仍需要它的诊断/对照构建。
#if C_K3_DIAG || C_TWO_STAGE_DIAG
#include "K3Baro.h"

#ifndef FLIGHT_HOST_TEST
extern unsigned long long mul32x32_64(unsigned int a, unsigned int b);
#endif

static s32 s_h[K3_BARO_N];
static u32 s_tick[K3_BARO_N];
static u8 s_head;
static u8 s_count;
static u32 s_seq;
static u8 s_have_seq;
static s32 s_vz_q16;
static u8 s_expired;
static u32 s_selftest;

// 沿用 VerticalFilter 的显式 32×32→64 位乘法，避免依赖 __muldi3。
static long long mul_s32_s64(s32 a, s32 b)
{
#ifdef FLIGHT_HOST_TEST
	return (long long)a * (long long)b;
#else
	unsigned long long p;
	u32 ua = a < 0 ? (u32)(-a) : (u32)a;
	u32 ub = b < 0 ? (u32)(-b) : (u32)b;
	p = mul32x32_64(ua, ub);
	if ((a < 0) != (b < 0)) return -(long long)p;
	return (long long)p;
#endif
}

// 64 位除以 32 位，避免 TC32 缺少 __divdi3。
static s32 div_s64_s32(long long num, s32 den)
{
	unsigned long long u, d, q = 0, r = 0;
	int neg = num < 0;
	int i;

	if (den == 0) return 0;
	u = neg ? (unsigned long long)(-num) : (unsigned long long)num;
	d = (unsigned long long)den;
	for (i = 63; i >= 0; i--) {
		r = (r << 1) | ((u >> i) & 1u);
		if (r >= d) {
			r -= d;
			q |= 1ull << i;
		}
	}
	return neg ? -(s32)q : (s32)q;
}

static s32 calc_slope_q16(const s32 *h, const u32 *tick, u8 n)
{
	u8 i;
	u32 t0 = tick[0];
	s32 sx = 0, sy = 0, sxx = 0, sxy = 0;

	if (n < 2) return 0;
	for (i = 0; i < n; i++) {
		s32 x = (s32)((tick[i] - t0) / 24000u); // 毫秒
		s32 y = h[i]; // 毫米
		sx += x;
		sy += y;
		sxx += x * x;
		sxy += x * y;
	}
	{
		s32 nn = n;
		long long den = mul_s32_s64(nn, sxx) - mul_s32_s64(sx, sx);
		long long num = mul_s32_s64(nn, sxy) - mul_s32_s64(sx, sy);
		if (den > 0) {
			s32 slope_mm_ms = div_s64_s32(mul_s32_s64((s32)num, 1000),
										 (s32)den);
			return (slope_mm_ms * 65536) / 1000;
		}
	}
	return 0;
}

static u32 selftest(void)
{
	s32 h[K3_BARO_N];
	u32 t[K3_BARO_N];
	u32 r = 0;
	s32 want = (24 * 65536) / 100; // 0.24 m/s，Q16
	for (int i = 0; i < 8; i++) {
		t[i] = 1000000u + (u32)i * 6000000u;
		h[i] = i * 60; // 60 mm / 250 ms = 0.24 m/s
	}
	if (calc_slope_q16(h, t, 8) > want - 100
		&& calc_slope_q16(h, t, 8) < want + 100) r |= 1u;
	for (int i = 0; i < 8; i++) h[i] = -i * 60;
	if (calc_slope_q16(h, t, 8) > -want - 100
		&& calc_slope_q16(h, t, 8) < -want + 100) r |= 2u;
	return r;
}

static void recompute(void)
{
	s32 h[K3_BARO_N];
	u32 t[K3_BARO_N];
	u8 i;
	for (i = 0; i < s_count; i++) {
		u8 k = (u8)((s_head + K3_BARO_N - s_count + i) % K3_BARO_N);
		h[i] = s_h[k];
		t[i] = s_tick[k];
	}
	s_vz_q16 = calc_slope_q16(h, t, s_count);
}

void K3Baro_Init(void)
{
	s_head = 0;
	s_count = 0;
	s_seq = 0;
	s_have_seq = 0;
	s_vz_q16 = 0;
	s_expired = 0;
	s_selftest = selftest();
}

void K3Baro_Add(s32 h_mm, u32 tick, u32 seq)
{
	if (s_have_seq && seq == s_seq) return;
	s_have_seq = 1;
	s_seq = seq;
	if (s_count && (s32)(tick - s_tick[(s_head + K3_BARO_N - 1u) % K3_BARO_N])
		> (s32)K3_BARO_MAX_AGE_TICKS) {
		s_expired = 1;
	}
	if (s_expired) {
		// 过期后旧样本全部作废，重新积累。
		s_head = 0;
		s_count = 0;
		s_expired = 0;
	}
	s_h[s_head] = h_mm;
	s_tick[s_head] = tick;
	s_head = (u8)((s_head + 1u) % K3_BARO_N);
	if (s_count < K3_BARO_N) s_count++;
	recompute();
}

void K3Baro_Get(u32 now, s32 *h_q16, s32 *vz_q16, u8 *valid)
{
	u8 idx;
	u32 age;

	*valid = 0;
	*vz_q16 = 0;
	if (s_count == 0) {
		*h_q16 = 0;
		return;
	}
	idx = (u8)((s_head + K3_BARO_N - 1u) % K3_BARO_N);
	*h_q16 = (s_h[idx] * 65536) / 1000;
	age = now - s_tick[idx];
	if (age > K3_BARO_MAX_AGE_TICKS) {
		s_expired = 1;
		return;
	}
	if (s_count < 2) return;
	*vz_q16 = s_vz_q16;
	*valid = 1;
}

u32 K3Baro_SelfTest(void)
{
	return s_selftest;
}
#endif
