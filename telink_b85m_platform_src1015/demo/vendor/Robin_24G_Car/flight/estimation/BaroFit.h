#ifndef BARO_FIT_H
#define BARO_FIT_H

#include <types.h>

typedef struct {
	s32 sum;            // 窗口内样本之和（单位随调用者，垂向估计中为相对毫米）
	s32 weighted_sum;   // Σ(index × sample)，index 从 0 到 n-1，单位同上
} BaroFit;

/* 窗口按下标 0 到 n-1 排列，下标越大表示越新的点。
 * 丢掉首点并整体左移后，其余各点的权重都减一，因此
 * weighted_sum 先减去 (sum - oldest)，新点再按 index=n-1 计入。 */
static inline void BaroFit_Replace(BaroFit *fit, s32 n, s32 oldest, s32 sample)
{
	fit->weighted_sum += (n - 1) * sample + oldest - fit->sum;
	fit->sum += sample - oldest;
}

/* 追加窗口内第 index 个样本；调用者保证 index 递增到 n-1。 */
static inline void BaroFit_Append(BaroFit *fit, s32 index, s32 sample)
{
	fit->weighted_sum += index * sample;
	fit->sum += sample;
}

/* 按固定索引间隔求最小二乘斜率：每增加一个采样下标的高度变化。
 * 设样本间隔为 5 ms，则乘 200 得到 mm/s；本式里
 * value = scale/6 × 每下标斜率，所以毫米输入取 scale=1200（6×200），
 * 厘米输入取 scale=120（6×20）。
 * 协方差和分母都用 32 位，先拆成商与余数再乘比例，避免溢出。 */
static inline s32 BaroFit_Slope(const BaroFit *fit, s32 n, u32 scale)
{
	s32 covariance2 = 2 * fit->weighted_sum - (n - 1) * fit->sum;
	u32 denominator = (u32)(n * (n * n - 1));
	u32 mag = covariance2 < 0 ? (u32)(-covariance2) : (u32)covariance2;
	/* 商和余数分别乘比例：商的部分不会溢出，余数部分先加半个分母再舍入。 */
	u32 value = (mag / denominator) * scale
		+ ((mag % denominator) * scale + denominator / 2u) / denominator;

	return covariance2 < 0 ? -(s32)value : (s32)value;
}

#endif
