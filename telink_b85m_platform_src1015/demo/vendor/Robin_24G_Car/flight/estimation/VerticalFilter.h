#ifndef VERTICAL_FILTER_H
#define VERTICAL_FILTER_H

#include <types.h>

// 两状态定点互补滤波器。
// h_q16：Q16 米（h_m = h_q16 / 65536）
// vz_q16：Q16 米/秒（vz_mps = vz_q16 / 65536）
// NED 向下为正。
typedef struct __attribute__((aligned(4))) {
	s32 h_q16;
	s32 vz_q16;
	s32 kh_q16;
	s32 kv_q16;
	s32 h_az_rem;
	s32 vz_az_rem;
	s32 h_hb_rem;
	s32 vz_hb_rem;
	s32 last_az_q16;
	u32 last_tick;
	u32 last_hb_seq;
	u8 have_tick;
	u8 have_az;
	u8 have_hb;
	u8 gap;
	u8 late_hb;
	u8 valid;
} VerticalFilter;

void VerticalFilter_Init(VerticalFilter *f, s32 h0_q16);
// 电脑端按 tau_s 生成 Q16 增益后写入；Kh 无量纲，Kv 单位 s^-1。
void VerticalFilter_InitGains(VerticalFilter *f, s32 h0_q16,
							 s32 kh_q16, s32 kv_q16);
// az_q16：Q16 m/s²；tick 为原始 24 MHz tick。返回 1 表示完成预测。
u8 VerticalFilter_Az(VerticalFilter *f, s32 az_q16, u32 tick);
// hb_q16：Q16 米；seq 相同则只修正一次；HB 时间戳用于补齐到采样时刻。
u8 VerticalFilter_Hb(VerticalFilter *f, s32 hb_q16, u32 seq, u32 tick);
s32 VerticalFilter_GetHq16(const VerticalFilter *f);
s32 VerticalFilter_GetVzQ16(const VerticalFilter *f);

#endif
