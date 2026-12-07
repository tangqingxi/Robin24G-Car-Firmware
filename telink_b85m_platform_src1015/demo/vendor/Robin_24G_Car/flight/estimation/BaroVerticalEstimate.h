#ifndef BARO_VERTICAL_ESTIMATE_H
#define BARO_VERTICAL_ESTIMATE_H

#include <types.h>

/*
 * 垂向气压估计器。
 *
 * 输入：BaroHb 产生的 64 Hz 温补压力零点/未滤波 HB。
 * 调用：200 Hz 控制拍调用 Step；每个新的有效 HB 调用 OnSample。
 * 处理：HB → 高度一阶低通（截止 C_VERTICAL_HEIGHT_FC_HZ）→ 最近
 *       C_VERTICAL_VZ_WINDOW_POINTS 个滤后高度点的最小二乘斜率。
 * 输出：Q16 米、Q16 米每秒，向上为正。
 * 有效：拟合窗口填满且压力样本未过期时 GetControl 返回 1；窗口中断、
 *       无效样本或超时都会清空窗口。
 */
void BaroVerticalEstimate_Init(void);
void BaroVerticalEstimate_OnSample(u32 sample_tick, u32 seq, s32 hb_q16,
								   u8 hb_flags);

/* 每个 200 Hz 控制拍调用一次；新样本首次参与本拍，无新样本时保持最近 HB。 */
void BaroVerticalEstimate_Step(u32 now);

/* 当前控制拍读取同拍结果；返回 1 表示窗口已满且压力未过期。 */
u8 BaroVerticalEstimate_GetControl(u32 now, s32 *h_q16, s32 *vz_q16,
								   u32 *sample_tick);

#ifdef FLIGHT_HOST_TEST
s32 BaroVerticalEstimate_GetHeightAlphaQ16(void);
#endif

#endif /* BARO_VERTICAL_ESTIMATE_H */
