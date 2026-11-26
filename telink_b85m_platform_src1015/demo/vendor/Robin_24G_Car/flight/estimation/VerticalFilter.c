#include "VerticalFilter.h"
#include "FlightConfig.h"

// Q16 米 / Q16 m/s；Kh=0.5，Kv=0.5 s^-1，固定参数，不用桌面高度反推。
#define VF_KH_Q16 32768
#define VF_KV_Q16 32768
#define VF_LONG_GAP_TICKS (100u * 24000u)

static s32 div_round(long long num, s32 den, s32 *rem)
{
	s32 q = (s32)(num / den);
	*rem = (s32)(num - (long long)q * den);
	return q;
}

void VerticalFilter_Init(VerticalFilter *f, s32 h0_q16)
{
	f->h_q16 = h0_q16;
	f->vz_q16 = 0;
	f->h_az_rem = 0;
	f->vz_az_rem = 0;
	f->h_hb_rem = 0;
	f->vz_hb_rem = 0;
	f->last_tick = 0;
	f->last_hb_seq = 0;
	f->have_tick = 0;
	f->have_hb = 0;
	f->gap = 0;
	f->valid = 0;
}

u8 VerticalFilter_Az(VerticalFilter *f, s32 az_q16, u32 tick)
{
	u32 dt_ticks;
	u32 dt_us;
	s32 old_vz;
	s32 new_vz;
	s32 dv;
	s32 dh;
	long long num;

	if (!f->have_tick) {
		f->last_tick = tick;
		f->have_tick = 1;
		return 1;
	}
	dt_ticks = tick - f->last_tick;
	f->last_tick = tick;
	if (dt_ticks == 0) return 0;
	if (dt_ticks > VF_LONG_GAP_TICKS) {
		// 超过 100 ms 暂停惯性积分，并标记缺口。
		f->gap = 1;
		return 0;
	}
	f->gap = 0;
	dt_us = (dt_ticks + 12u) / 24u;

	old_vz = f->vz_q16;
	num = (long long)az_q16 * (s32)dt_us;
	dv = div_round(num, 1000000, &f->vz_az_rem);
	new_vz = old_vz + dv;
	f->vz_q16 = new_vz;

	num = (long long)(old_vz + new_vz) * (s32)dt_us;
	dh = div_round(num, 2000000, &f->h_az_rem);
	f->h_q16 += dh;
	f->valid = 1;
	return 1;
}

u8 VerticalFilter_Hb(VerticalFilter *f, s32 hb_q16, u32 seq, u32 tick)
{
	s32 e;
	s32 dh;
	s32 dv;

	if (f->have_hb && seq == f->last_hb_seq) {
		return 0;
	}
	f->have_hb = 1;
	f->last_hb_seq = seq;
	(void)tick;
	e = hb_q16 - f->h_q16;
	dh = div_round((long long)e * VF_KH_Q16, 65536, &f->h_hb_rem);
	dv = div_round((long long)e * VF_KV_Q16, 65536, &f->vz_hb_rem);
	f->h_q16 += dh;
	f->vz_q16 += dv;
	f->valid = 1;
	return 1;
}

s32 VerticalFilter_GetHq16(const VerticalFilter *f) { return f->h_q16; }
s32 VerticalFilter_GetVzQ16(const VerticalFilter *f) { return f->vz_q16; }
