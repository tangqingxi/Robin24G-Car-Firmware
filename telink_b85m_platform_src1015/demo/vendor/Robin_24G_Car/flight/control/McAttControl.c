/*
 * McAttControl.c
 *
 * 四元数姿态 P 控制。当前姿态和期望姿态均表示从机体坐标系到局部
 * 水平坐标系的旋转，输出为机体三轴期望角速度，单位 rad/s。
 *
 *   姿态误差四元数 = normalize(conj(当前姿态) ⊗ 期望姿态)
 *   误差四元数标量部分为负时整体取反，选择最短旋转；
 *   标量部分为零时，用矢量部分首个非零分量的符号统一方向。
 *
 *   期望角速度 = 姿态 P 增益 × (2 × 误差四元数矢量部分)
 *                + 当前姿态投影后的偏航角速度前馈
 *
 * 角度误差直接取 2 × 误差四元数矢量部分，不调用 arcsin。
 * 全程使用有界 32 位整数；失败时三轴清零并输出 valid=0。
 */
#include "McAttControl.h"
#include "FlightConfig.h"
#include "McControlTuning.h"

#define ATT_ONE       32768
#define ATT_S32_MAX   2147483647
#define ATT_S32_MIN   (-2147483647 - 1)

static const s32 s_att_kp_q16[3] = {
	MC_ATT_KP_ROLL_Q16, MC_ATT_KP_PITCH_Q16, MC_ATT_KP_YAW_Q16
};

static u32 att_abs_u32(s32 v)
{
	return (v < 0) ? ((u32)(-(v + 1)) + 1u) : (u32)v;
}

static u8 att_add_checked(s32 a, s32 b, s32 *out)
{
	if (b > 0 && a > ATT_S32_MAX - b) return 0;
	if (b < 0 && a < ATT_S32_MIN - b) return 0;
	*out = a + b;
	return 1;
}

/* 16 位分段计算 32×32 无符号乘积。 */
static void att_prod_u32(u32 a, u32 b, u32 *lo, u32 *hi)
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
 * 计算 a×b/den 并四舍五入，den>0。完整乘积用低/高两个 32 位字保存，
 * 再用逐位长除法求商；结果不可表示时返回失败。
 */
static u8 att_mul_div_round(s32 a, s32 b, s32 den, s32 *out)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 lo, hi, rem = 0, qlo = 0, qhi = 0;
	u32 den_u, half;
	int i;

	if (den <= 0) return 0;
	den_u = (u32)den;
	att_prod_u32(att_abs_u32(a), att_abs_u32(b), &lo, &hi);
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
		*out = (qlo == 0x80000000u) ? ATT_S32_MIN : -(s32)qlo;
	} else {
		*out = (s32)qlo;
	}
	return 1;
}

static u32 att_isqrt(u32 x)
{
	u32 res = 0;
	u32 bit = 1u << 30;

	while (bit > x) bit >>= 2;
	while (bit) {
		if (x >= res + bit) {
			x -= res + bit;
			res = (res >> 1) + bit;
		} else {
			res >>= 1;
		}
		bit >>= 2;
	}
	return res;
}

/* 将四元数归一化为单位四元数；零范数或数值异常时返回失败。 */
static u8 att_qnorm(s32 q[4])
{
	u32 n2 = 0;
	u32 n;
	int i;

	for (i = 0; i < 4; i++) {
		u32 a = att_abs_u32(q[i]);
		u32 sq;

		if (a > 0xFFFFu) return 0;
		sq = a * a;
		if (sq > 0xFFFFFFFFu - n2) return 0;
		n2 += sq;
	}
	n = att_isqrt(n2);
	if (!n) return 0;
	for (i = 0; i < 4; i++) {
		s32 num = q[i] * ATT_ONE;
		s32 den = (s32)n;

		if (num >= 0) q[i] = (num + den / 2) / den;
		else q[i] = -(((-num) + den / 2) / den);
	}
	return 1;
}

/* 四元数分量乘法；按“整数 32768 表示 1.0”的约定四舍五入。 */
static s32 att_mul_q15(s32 a, s32 b)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 m = att_abs_u32(a) * att_abs_u32(b);
	s32 q = (s32)((m + 16384u) >> 15);

	return neg ? -q : q;
}

/* 计算 conj(当前姿态) ⊗ 期望姿态，得到姿态误差四元数。 */
static void att_qmul_conj(s32 out[4], const s32 q[4], const s32 d[4])
{
	out[0] = att_mul_q15(q[0], d[0]) + att_mul_q15(q[1], d[1])
		   + att_mul_q15(q[2], d[2]) + att_mul_q15(q[3], d[3]);
	out[1] = att_mul_q15(q[0], d[1]) - att_mul_q15(q[1], d[0])
		   - att_mul_q15(q[2], d[3]) + att_mul_q15(q[3], d[2]);
	out[2] = att_mul_q15(q[0], d[2]) + att_mul_q15(q[1], d[3])
		   - att_mul_q15(q[2], d[0]) - att_mul_q15(q[3], d[1]);
	out[3] = att_mul_q15(q[0], d[3]) - att_mul_q15(q[1], d[2])
		   + att_mul_q15(q[2], d[1]) - att_mul_q15(q[3], d[0]);
}

/* 选取最短旋转；w=0 时用首个非零向量分量定整体符号。 */
static void att_shortest(s32 q[4])
{
	int i;

	if (q[0] < 0) {
		for (i = 0; i < 4; i++) q[i] = -q[i];
		return;
	}
	if (q[0] != 0) return;
	for (i = 1; i < 4; i++) {
		if (q[i] > 0) return;
		if (q[i] < 0) {
			for (i = 0; i < 4; i++) q[i] = -q[i];
			return;
		}
	}
}

static void att_zero(McAttControlOutput *out)
{
	out->omega_d_q10[0] = 0;
	out->omega_d_q10[1] = 0;
	out->omega_d_q10[2] = 0;
	out->valid = 0;
}

void McAttControl_Update(const s32 q_est[4], u8 q_valid,
						 const AttitudeThrustSetpointOutput *sp,
						 McAttControlOutput *out)
{
	s32 qn[4], qd[4], qe[4], h[3], omega[3];
	s32 xx, yy;
	int i;

	if (!out) return;
	att_zero(out);
	if (!q_est || !q_valid || !sp || !sp->valid) return;

	for (i = 0; i < 4; i++) {
		qn[i] = q_est[i];
		qd[i] = sp->q_d[i];
	}
	if (!att_qnorm(qn) || !att_qnorm(qd)) return;

	att_qmul_conj(qe, qn, qd);
	if (!att_qnorm(qe)) return;
	att_shortest(qe);

	/*
	 * R(q)^T×[0,0,1] 是 NED 向下单位向量在机体 FRD 中的表示，
	 * 即旋转矩阵的第三行。它把绕竖直轴的偏航角速度前馈投影到
	 * 三个机体轴，倾斜时前馈会分布在多个轴上。
	 */
	xx = att_mul_q15(qn[1], qn[1]);
	yy = att_mul_q15(qn[2], qn[2]);
	h[0] = 2 * (att_mul_q15(qn[1], qn[3])
				- att_mul_q15(qn[0], qn[2]));
	h[1] = 2 * (att_mul_q15(qn[2], qn[3])
				+ att_mul_q15(qn[0], qn[1]));
	h[2] = ATT_ONE - 2 * (xx + yy);

	for (i = 0; i < 3; i++) {
		s32 p_term, ff_term;

		// 姿态 P 反馈：增益（单位 s⁻¹）× 姿态误差角向量，得到 rad/s。
		if (!att_mul_div_round(s_att_kp_q16[i], qe[i + 1],
							   1 << 20, &p_term)) {
			return;
		}
		// 偏航前馈投影：方向余弦 × 绕竖直轴角速度，得到机体轴 rad/s。
		if (!att_mul_div_round(h[i], sp->yaw_rate_ff_q10,
							   ATT_ONE, &ff_term)) {
			return;
		}
		if (!att_add_checked(p_term, ff_term, &omega[i])) return;
	}

	for (i = 0; i < 3; i++) out->omega_d_q10[i] = omega[i];
	out->valid = 1;
}
