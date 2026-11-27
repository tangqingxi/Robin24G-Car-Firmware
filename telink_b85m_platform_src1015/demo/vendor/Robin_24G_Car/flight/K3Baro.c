#include "FlightConfig.h"
#if C_K3_DIAG
#include "K3Baro.h"

static s32 s_h[K3_BARO_N];
static u32 s_tick[K3_BARO_N];
static u8 s_head;
static u8 s_count;
static u32 s_seq;
static u8 s_have_seq;

void K3Baro_Init(void)
{
	s_head = 0;
	s_count = 0;
	s_seq = 0;
	s_have_seq = 0;
}

void K3Baro_Add(s32 h_mm, u32 tick, u32 seq)
{
	if (s_have_seq && seq == s_seq) return;
	s_have_seq = 1;
	s_seq = seq;
	s_h[s_head] = h_mm;
	s_tick[s_head] = tick;
	s_head = (u8)((s_head + 1u) % K3_BARO_N);
	if (s_count < K3_BARO_N) s_count++;
}

void K3Baro_Get(u32 now, s32 *h_q16, s32 *vz_q16, u8 *valid)
{
	u8 i;
	u8 idx;
	u32 t0;
	s32 sx = 0, sy = 0, sxx = 0, sxy = 0;
	u32 age;

	*valid = 0;
	if (s_count == 0) {
		*h_q16 = 0;
		*vz_q16 = 0;
		return;
	}
	idx = (u8)((s_head + K3_BARO_N - 1u) % K3_BARO_N);
	*h_q16 = (s_h[idx] * 65536) / 1000;
	*vz_q16 = 0;
	age = now - s_tick[idx];
	if (age > 2500u * 24000u) return; // HB 超过 2.5 s 视为过期
	if (s_count < 2) {
		*valid = 1;
		return;
	}
	t0 = s_tick[(s_head + K3_BARO_N - s_count) % K3_BARO_N];
	for (i = 0; i < s_count; i++) {
		u8 k = (u8)((s_head + K3_BARO_N - s_count + i) % K3_BARO_N);
		s32 x = (s32)((s_tick[k] - t0) / 24000u); // 毫秒
		s32 y = s_h[k]; // mm
		sx += x;
		sy += y;
		sxx += x * x;
		sxy += x * y;
	}
	{
		s32 n = s_count;
		s32 den = n * sxx - sx * sx;
		if (den > 0) {
			s32 num = n * sxy - sx * sy;
			s32 slope_mm_s = (num * 1000) / den; // mm/s
			*vz_q16 = (slope_mm_s * 65536) / 1000;
		}
	}
	*valid = 1;
}
#endif
