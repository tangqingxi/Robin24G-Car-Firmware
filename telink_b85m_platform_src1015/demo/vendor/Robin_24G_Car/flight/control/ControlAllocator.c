/*
 * ControlAllocator.c
 *
 * 十字型机架控制分配：总推力和三轴目标力矩 → 四路带符号目标推力。
 *
 * 机体系 FRD：+X 机头、+Y 右侧、+Z 机腹；总推力沿机体向上方向。
 * 输入输出轴序和单位见 ControlAllocator.h。
 *
 * 解析关系：
 *   f_front = T/4 + τy/(2×Lp) − τz/(4×κ)
 *   f_rear  = T/4 − τy/(2×Lp) − τz/(4×κ)
 *   f_left  = T/4 + τx/(2×Lr) + τz/(4×κ)
 *   f_right = T/4 − τx/(2×Lr) + τz/(4×κ)
 *
 * 正滚转使左侧增推、右侧减推；正俯仰使前侧增推、后侧减推；
 * 正偏航使左右增推、前后减推。
 *
 * 本模块只计算请求值，不做限幅、裁剪或重新分配。多个中间量用低/高
 * 两个 32 位字保存，避免可表示的最终结果因中间加减溢出被误判。
 * 输入无效、模型参数非法或最终结果不能表示时，四路清零。
 */
#include "ControlAllocator.h"
#include "MotorMixer.h"
#include "model.h"

#define ALLOC_SCALE_ROLL_PITCH  2048
#define ALLOC_SCALE_YAW         1024

static u8 alloc_neg_checked(s32 a, s32 *out)
{
	if (a == (-2147483647 - 1)) return 0;
	*out = -a;
	return 1;
}

/* 16 位分段计算 32×32 无符号乘积，输出低/高 32 位。 */
static void alloc_prod_u32(u32 a, u32 b, u32 *lo, u32 *hi)
{
	u32 a0 = a & 0xFFFFu, a1 = a >> 16;
	u32 b0 = b & 0xFFFFu, b1 = b >> 16;
	u32 p0 = a0 * b0, p1 = a0 * b1, p2 = a1 * b0, p3 = a1 * b1;
	u32 l = p0, h = 0, t;

	t = p1 << 16;
	l += t;
	if (l < t) h++;
	h += p1 >> 16;
	t = p2 << 16;
	l += t;
	if (l < t) h++;
	h += p2 >> 16;
	h += p3;
	*lo = l;
	*hi = h;
}

/*
 * 计算 a×scale/den 并四舍五入，den>0。
 * 完整乘积用两个 32 位字保存，再逐位除，避免中间乘积回绕。
 */
static u8 alloc_mul_div_round(s32 a, s32 scale, s32 den, s32 *out)
{
	u8 neg = ((a < 0) != (scale < 0)) ? 1u : 0u;
	u32 lo, hi, rem = 0, qlo = 0, qhi = 0;
	u32 den_u, half, au, su;
	int i;

	if (den <= 0 || scale < 0) return 0;
	au = (a < 0) ? ((u32)(-(a + 1)) + 1u) : (u32)a;
	su = (u32)scale;
	alloc_prod_u32(au, su, &lo, &hi);
	den_u = (u32)den;
	for (i = 63; i >= 0; i--) {
		u32 bit = (i >= 32) ? ((hi >> (i - 32)) & 1u)
							: ((lo >> i) & 1u);

		rem = (rem << 1) | bit;
		if (rem >= den_u) {
			rem -= den_u;
			if (i >= 32) qhi |= 1u << (i - 32);
			else qlo |= 1u << i;
		}
	}
	half = den_u / 2u + (den_u & 1u);
	if (rem >= half) {
		if (qlo == 0xFFFFFFFFu) {
			qlo = 0;
			qhi++;
		} else {
			qlo++;
		}
	}
	if (qhi != 0u) return 0;
	if (!neg && qlo > 0x7FFFFFFFu) return 0;
	if (neg && qlo > 0x80000000u) return 0;
	if (neg) {
		*out = (qlo == 0x80000000u) ? (-2147483647 - 1) : -(s32)qlo;
	} else {
		*out = (s32)qlo;
	}
	return 1;
}

/* 64 位二补码累加器加一个有符号 32 位量；只用于最终结果判定。 */
static void alloc_add64(u32 *hi, u32 *lo, s32 v)
{
	u32 vlo = (u32)v;
	u32 vhi = (v < 0) ? 0xFFFFFFFFu : 0u;
	u32 old = *lo;

	*lo = old + vlo;
	*hi += vhi + ((*lo < old) ? 1u : 0u);
}

/* 三个有符号 32 位量相加；最终结果必须能放回 s32。 */
static u8 alloc_sum3(s32 a, s32 b, s32 c, s32 *out)
{
	u32 hi, lo;

	hi = (a < 0) ? 0xFFFFFFFFu : 0u;
	lo = (u32)a;
	alloc_add64(&hi, &lo, b);
	alloc_add64(&hi, &lo, c);
	if (hi == 0u && lo <= 0x7FFFFFFFu) {
		*out = (s32)lo;
		return 1;
	}
	if (hi == 0xFFFFFFFFu && lo >= 0x80000000u) {
		*out = (s32)lo;
		return 1;
	}
	return 0;
}

static void alloc_zero(ControlAllocatorOutput *out)
{
	out->thrust_q16[0] = 0;
	out->thrust_q16[1] = 0;
	out->thrust_q16[2] = 0;
	out->thrust_q16[3] = 0;
	out->valid = 0;
	out->feasible = 0;
}

void ControlAllocator_Update(s32 total_q16, const s32 tau_q20[3],
							 u8 input_valid, ControlAllocatorOutput *out)
{
	s32 common, r, p, y, nr, np, ny, f[4];
	s32 lr = MODEL_ARM_ROLL_Q16;
	s32 lp = MODEL_ARM_PITCH_Q16;
	s32 kappa = MODEL_KAPPA_Q16;
	int i;

	if (!out) return;
	alloc_zero(out);
	if (!input_valid || !tau_q20 || total_q16 < 0) return;

	// 模型参数必须为正值，否则力矩无法换算出有限的推力差。
	if (lr <= 0 || lp <= 0 || kappa <= 0) return;

	common = total_q16 / 4;

	/*
	 * 力矩 → 单路推力差：
	 *   r = τx/(2×Lr)，p = τy/(2×Lp)，y = τz/(4×κ)。
	 * 2048 和 1024 把 N·m、m、无量纲比例对齐到 N 的整数表示。
	 */
	if (!alloc_mul_div_round(tau_q20[0], ALLOC_SCALE_ROLL_PITCH, lr, &r)
		|| !alloc_mul_div_round(tau_q20[1], ALLOC_SCALE_ROLL_PITCH, lp, &p)
		|| !alloc_mul_div_round(tau_q20[2], ALLOC_SCALE_YAW, kappa, &y)
		|| !alloc_neg_checked(r, &nr)
		|| !alloc_neg_checked(p, &np)
		|| !alloc_neg_checked(y, &ny)) {
		return;
	}

	// 四路请求保留解析结果原值；加法和中间量用 64 位累加判定。
	if (!alloc_sum3(common, p, ny, &f[0])
		|| !alloc_sum3(common, np, ny, &f[1])
		|| !alloc_sum3(common, r, y, &f[2])
		|| !alloc_sum3(common, nr, y, &f[3])) {
		return;
	}

	// 负推力或超过单路模型上限时仍保留请求值，只标记不可实现。
	out->feasible = 1;
	for (i = 0; i < 4; i++) {
		out->thrust_q16[i] = f[i];
		if (f[i] < 0 || f[i] > MOTOR_THRUST_MAX_Q16) {
			out->feasible = 0;
		}
	}
	out->valid = 1;
}
