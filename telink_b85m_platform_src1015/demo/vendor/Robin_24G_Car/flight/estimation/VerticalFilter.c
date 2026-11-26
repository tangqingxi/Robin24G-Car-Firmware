#include "VerticalFilter.h"

// Q16 米 / Q16 m/s；Kh=0.5，Kv=0.5 s^-1，固定参数，不用桌面高度反推。
// 64 位中间乘法；每路除法余数留到下一拍，避免 5 ms 小位移被反复丢。
#define VF_KH_DEFAULT_Q16 32768
#define VF_KV_DEFAULT_Q16 32768
#define VF_LONG_GAP_TICKS (100u * 24000u)

#ifndef FLIGHT_HOST_TEST
extern unsigned long long mul32x32_64(unsigned int a, unsigned int b);
#endif

static long long mul_s32_s64(s32 a, s32 b)
{
#ifdef FLIGHT_HOST_TEST
	// 主机直接用 64 位乘法，便于与板端结果对照。
	return (long long)a * (long long)b;
#else
	unsigned long long p;
	u32 ua = a < 0 ? (u32)(-a) : (u32)a;
	u32 ub = b < 0 ? (u32)(-b) : (u32)b;

	// TC32 的 mul32x32_64 返回 r0=低 32 位、r1=高 32 位，
	// 避免调用现有 32 位 __muldi3 造成高 32 位丢失。
	p = mul32x32_64(ua, ub);
	if ((a < 0) != (b < 0)) return -(long long)p;
	return (long long)p;
#endif
}

static s32 div_round(long long num, s32 den, s32 *rem)
{
	unsigned long long u;
	unsigned long long d;
	unsigned long long q = 0;
	unsigned long long r = 0;
	int neg;
	int i;

	num += *rem;
	neg = num < 0;
	// TC32 不提供 __divdi3，这里用 64 位移位长除法；商回写 Q16 状态。
	u = neg ? (unsigned long long)(-num) : (unsigned long long)num;
	d = (unsigned long long)den;
	for (i = 63; i >= 0; i--) {
		r = (r << 1) | ((u >> i) & 1u);
		if (r >= d) {
			r -= d;
			q |= 1ull << i;
		}
	}
	*rem = neg ? -(s32)r : (s32)r;
	return neg ? -(s32)q : (s32)q;
}

static void propagate(VerticalFilter *f, s32 az_q16, u32 dt_ticks)
{
	u32 dt_us;
	s32 old_vz;
	s32 new_vz;
	s32 dv;
	s32 dh;

	dt_us = (dt_ticks + 12u) / 24u;
	old_vz = f->vz_q16;
	dv = div_round(mul_s32_s64(az_q16, (s32)dt_us), 1000000,
				   &f->vz_az_rem);
	new_vz = old_vz + dv;
	f->vz_q16 = new_vz;
	dh = div_round(mul_s32_s64(old_vz + new_vz, (s32)dt_us), 2000000,
				   &f->h_az_rem);
	f->h_q16 += dh;
}

void VerticalFilter_InitGains(VerticalFilter *f, s32 h0_q16,
							 s32 kh_q16, s32 kv_q16)
{
	f->h_q16 = h0_q16;
	f->vz_q16 = 0;
	f->kh_q16 = kh_q16;
	f->kv_q16 = kv_q16;
	f->h_az_rem = 0;
	f->vz_az_rem = 0;
	f->h_hb_rem = 0;
	f->vz_hb_rem = 0;
	f->last_az_q16 = 0;
	f->last_tick = 0;
	f->last_hb_seq = 0;
	f->have_tick = 0;
	f->have_az = 0;
	f->have_hb = 0;
	f->gap = 0;
	f->late_hb = 0;
	f->valid = 0;
}

void VerticalFilter_Init(VerticalFilter *f, s32 h0_q16)
{
	VerticalFilter_InitGains(f, h0_q16, VF_KH_DEFAULT_Q16,
							 VF_KV_DEFAULT_Q16);
}

u8 VerticalFilter_Az(VerticalFilter *f, s32 az_q16, u32 tick)
{
	u32 dt_ticks = 0;

	if (!f->have_tick) {
		f->last_tick = tick;
		f->last_az_q16 = az_q16;
		f->have_tick = 1;
		f->have_az = 1;
		return 1;
	}
	dt_ticks = tick - f->last_tick;
	if (dt_ticks == 0) {
		f->last_az_q16 = az_q16;
		f->have_az = 1;
		return 0;
	}
	if (dt_ticks > VF_LONG_GAP_TICKS) {
		// 超过 100 ms 暂停惯性积分，并标记缺口。
		f->last_tick = tick;
		f->last_az_q16 = az_q16;
		f->have_az = 1;
		f->gap = 1;
		return 0;
	}
	// 从上一拍推进到本拍；区间使用上一拍的 az，HB 交错时同一规则。
	if (f->have_az) {
		propagate(f, f->last_az_q16, dt_ticks);
	}
	f->last_tick = tick;
	f->last_az_q16 = az_q16;
	f->have_az = 1;
	f->gap = 0;
	f->valid = 1;
	return 1;
}

u8 VerticalFilter_Hb(VerticalFilter *f, s32 hb_q16, u32 seq, u32 tick)
{
	s32 e;
	s32 dh;
	s32 dv;
	u32 dt_ticks;

	if (f->have_hb && seq == f->last_hb_seq) {
		return 0;
	}
	if (f->have_tick) {
		if ((s32)(tick - f->last_tick) < 0) {
			// 迟到 HB：不把时间戳倒退，也不重复积分；
			// 直接在当前状态上修正，下一拍 AZ 仍从 last_tick 继续。
			f->late_hb = 1;
		} else {
			dt_ticks = tick - f->last_tick;
			if (dt_ticks > VF_LONG_GAP_TICKS) {
				f->gap = 1;
			} else if (dt_ticks && f->have_az) {
				// 气压样本落在两个 AZ 之间：先推进到气压时刻。
				propagate(f, f->last_az_q16, dt_ticks);
				f->gap = 0;
			}
			f->last_tick = tick;
			f->late_hb = 0;
		}
	} else {
		f->have_tick = 1;
		f->last_tick = tick;
	}
	f->have_hb = 1;
	f->last_hb_seq = seq;

	e = hb_q16 - f->h_q16;
	dh = div_round(mul_s32_s64(e, f->kh_q16), 65536, &f->h_hb_rem);
	dv = div_round(mul_s32_s64(e, f->kv_q16), 65536, &f->vz_hb_rem);
	f->h_q16 += dh;
	f->vz_q16 += dv;
	f->valid = 1;
	return 1;
}

s32 VerticalFilter_GetHq16(const VerticalFilter *f) { return f->h_q16; }
s32 VerticalFilter_GetVzQ16(const VerticalFilter *f) { return f->vz_q16; }
