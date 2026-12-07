#ifndef BARO_FIT_H
#define BARO_FIT_H

#include <types.h>

typedef struct {
	s32 sum;
	s32 weighted_sum;
} BaroFit;

/* 窗口按下标 0 到 n-1 排序，移出首点后，其余点的权重均减一。 */
static inline void BaroFit_Replace(BaroFit *fit, s32 n, s32 oldest, s32 sample)
{
	fit->weighted_sum += (n - 1) * sample + oldest - fit->sum;
	fit->sum += sample - oldest;
}

static inline void BaroFit_Append(BaroFit *fit, s32 index, s32 sample)
{
	fit->weighted_sum += index * sample;
	fit->sum += sample;
}

/* 按 5 ms 网格求拟合斜率。毫米输入换算到 mm/s 用 1200，换算到 cm/s 用 120。 */
static inline s32 BaroFit_Slope(const BaroFit *fit, s32 n, u32 scale)
{
	s32 covariance2 = 2 * fit->weighted_sum - (n - 1) * fit->sum;
	u32 denominator = (u32)(n * (n * n - 1));
	u32 mag = covariance2 < 0 ? (u32)(-covariance2) : (u32)covariance2;
	/* 拆成商和余数，避免协方差乘比例时超过 32 位。 */
	u32 value = (mag / denominator) * scale
		+ ((mag % denominator) * scale + denominator / 2u) / denominator;

	return covariance2 < 0 ? -(s32)value : (s32)value;
}

#endif
