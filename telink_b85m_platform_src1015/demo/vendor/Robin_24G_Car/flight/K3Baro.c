#include "FlightConfig.h"
#if C_K3_DIAG
#include "K3Baro.h"

static s32 s_h[K3_BARO_N];
static u32 s_tick[K3_BARO_N];
static u8 s_head;
static u8 s_count;
static u32 s_seq;
static u8 s_have_seq;
static s32 s_vz_q16;
static u8 s_expired;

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

static void recompute(void)
{
	u8 i;
	u32 t0;
	s32 sx = 0, sy = 0, sxx = 0, sxy = 0;

	s_vz_q16 = 0;
	if (s_count < 2) return;
	t0 = s_tick[(s_head + K3_BARO_N - s_count) % K3_BARO_N];
	for (i = 0; i < s_count; i++) {
		u8 k = (u8)((s_head + K3_BARO_N - s_count + i) % K3_BARO_N);
		s32 x = (s32)((s_tick[k] - t0) / 24000u); // 毫秒
		s32 y = s_h[k]; // 毫米
		sx += x;
		sy += y;
		sxx += x * x;
		sxy += x * y;
	}
	{
		s32 n = s_count;
		long long den = (long long)n * sxx - (long long)sx * sx;
		long long num = (long long)n * sxy - (long long)sx * sy;
		if (den > 0) {
			// 先算 mm/ms，再换成 mm/s 和 Q16 m/s。
			s32 slope_mm_ms = div_s64_s32(num * 1000, (s32)den);
			s_vz_q16 = (slope_mm_ms * 65536) / 1000;
		}
	}
}

void K3Baro_Init(void)
{
	s_head = 0;
	s_count = 0;
	s_seq = 0;
	s_have_seq = 0;
	s_vz_q16 = 0;
	s_expired = 0;
}

void K3Baro_Add(s32 h_mm, u32 tick, u32 seq)
{
	if (s_have_seq && seq == s_seq) return;
	s_have_seq = 1;
	s_seq = seq;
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
	if (age > 2500u * 24000u) {
		s_expired = 1;
		return;
	}
	if (s_count < 2) return;
	*vz_q16 = s_vz_q16;
	*valid = 1;
}
#endif
