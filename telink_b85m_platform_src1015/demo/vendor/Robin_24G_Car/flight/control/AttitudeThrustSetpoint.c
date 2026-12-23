/*
 * AttitudeThrustSetpoint.c
 *
 * 统一姿态与推力给定。
 *
 * 坐标约定：局部水平系为 NED，向下为正；机体系为 FRD，+X 指向机头、
 * +Y 指向右侧、+Z 指向机腹。
 *
 * Stabilized 直接沿用 ManualSetpoint 的姿态、推力和偏航前馈；
 * Altitude 根据期望加速度和航向解算姿态与推力：
 *   u = [0,0,g] − a_d                推力需要提供的加速度
 *   T_d = m × ||u||                   总推力
 *   b_3,d = u / ||u||                 期望机体 Z 轴
 *   b_1,d = sign(b_3,d,D) × normalize(y_heading × b_3,d)
 *   b_2,d = b_3,d × b_1,d
 *   q_d = quaternion([b_1,d, b_2,d, b_3,d])
 *
 * 其中 a_d 为 NED 期望加速度 [a_N,d, a_E,d, a_D,d]，单位 m/s²；
 * y_heading = [−sinψ_d, cosψ_d, 0]；当 b_3,d 的向下分量为负时
 * 翻转叉积得到的机头轴，使机头水平投影仍指向期望航向。
 *
 * 本模块只生成给定，不驱动电机，也不对加速度、倾角或推力新增限幅。
 * 所有运算使用有界 32 位整数；结果无法表示或姿态退化时 valid=0。
 */
#include "AttitudeThrustSetpoint.h"
#include "FlightConfig.h"
#include "model.h"

#define ATS_ONE            32768
#define ATS_S32_MAX        2147483647
#define ATS_S32_MIN        (-2147483647 - 1)
#define ATS_SCALED_MAX     32767    // 方向向量等比缩放后的最大分量上限
#define ATS_SCALED_HALF    16383    // 不超过此值时继续放大，提高方向精度
#define ATS_NOSE_H_MIN     256      // 机头水平投影最小模长，低于此值航向不可确定
#define ATS_T_DEN6         15625    // 质量 mg 与 kg 换算中 1e6 = 2^6 × 15625 的因子
#define ATS_SCALE_MIN_EXP  (-17)    // 最大分量最多右移 17 位，避免缩放平方溢出

static u32 ats_abs_u32(s32 v)
{
	return (v < 0) ? ((u32)(-(v + 1)) + 1u) : (u32)v;
}

static s32 ats_round_div_s32(s32 num, s32 den)
{
	if (den <= 0) return 0;
	if (num >= 0) return (num + den / 2) / den;
	return -(((-num) + den / 2) / den);
}

static u8 ats_add_checked(s32 a, s32 b, s32 *out)
{
	if (b > 0 && a > ATS_S32_MAX - b) return 0;
	if (b < 0 && a < ATS_S32_MIN - b) return 0;
	*out = a + b;
	return 1;
}

static u8 ats_sub_checked(s32 a, s32 b, s32 *out)
{
	if (b < 0 && a > ATS_S32_MAX + b) return 0;
	if (b > 0 && a < ATS_S32_MIN + b) return 0;
	*out = a - b;
	return 1;
}

static u8 ats_neg_checked(s32 a, s32 *out)
{
	if (a == ATS_S32_MIN) return 0;
	*out = -a;
	return 1;
}

/* 16 位分段计算 32×32 无符号乘积，输出低/高 32 位。不使用 64 位类型。 */
static void ats_prod_u32(u32 a, u32 b, u32 *lo, u32 *hi)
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

/* 有符号乘法；乘积超出 32 位可表示范围时返回 0。 */
static u8 ats_mul32_checked(s32 a, s32 b, s32 *out)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 lo, hi, mag;

	ats_prod_u32(ats_abs_u32(a), ats_abs_u32(b), &lo, &hi);
	if (hi != 0) return 0;
	mag = lo;
	if (!neg && mag > 0x7FFFFFFFu) return 0;
	if (neg && mag > 0x80000000u) return 0;
	if (neg) {
		if (mag == 0x80000000u) *out = ATS_S32_MIN;
		else *out = -(s32)mag;
	} else {
		*out = (s32)mag;
	}
	return 1;
}

/*
 * 由缩放后的推力加速度范数计算总推力。
 *
 * 方向解算时三轴加速度共用一个缩放指数 scale_exp：
 *   sc = u × 2^scale_exp
 *   S = ||sc||
 * 因此原始加速度范数 ||u|| = S × 2^(-scale_exp)。
 * 总推力仍为
 *   T_d = m × ||u|| = m × S × 2^(-scale_exp)。
 *
 * 质量以 mg 保存，换算成 kg 需要除以 1e6；1e6 = 2^6 × 15625。
 * 为避免“质量 × S”中间乘积超过 32 位，把质量拆成
 *   m = Q × 15625 + R
 * 先求 B = floor(m × S / 15625) 和余数，再按缩放指数还原。
 * B 用低/高两个 32 位字保存，后续乘除和舍入仍保持有界。
 */
static u8 ats_thrust_from_norm(s32 S, int scale_exp, s32 *out)
{
	u32 mass, mq, mr, rp, blo, bhi, base, rem;
	u32 t1, t2, scale, den, qb, rb, c;
	s32 mass_s = MODEL_MASS_MG;
	int sh;

	if (S <= 0 || mass_s <= 0) return 0;
	mass = (u32)mass_s;

	// A/15625 的低/高 32 位；R×S≤15624×56755，仍在 u32 内。
	mq = mass / ATS_T_DEN6;
	mr = mass % ATS_T_DEN6;
	ats_prod_u32(mq, (u32)S, &blo, &bhi);
	rp = mr * (u32)S;
	base = rp / ATS_T_DEN6;
	rem = rp % ATS_T_DEN6;
	t1 = blo + base;
	if (t1 < blo) bhi++;
	blo = t1;

	if (scale_exp > 0) {
		// T=floor(B/2^(6+scale_exp))；先右移再除，保持原向零取整语义。
		sh = 6 + scale_exp;
		qb = (bhi << (32 - sh)) | (blo >> sh);
		if (qb > 0x7FFFFFFFu) return 0;
		*out = (s32)qb;
		return 1;
	}

	sh = -scale_exp;
	if (sh >= 6) {
		// T=B×2^(sh-6)+round(rem×2^(sh-6)/15625)。
		scale = 1u << (sh - 6);
		if (bhi != 0u || blo > 0x7FFFFFFFu / scale) return 0;
		t1 = blo * scale;
		t2 = (rem * scale + ATS_T_DEN6 / 2u) / ATS_T_DEN6;
		return ats_add_checked((s32)t1, (s32)t2, out);
	}

	// sh<6：T=round(A/(15625×2^(6-sh)))。把 B 拆成商 qb 和余数 rb，
	// 余数 c=rb×15625+rem 已小于分母，只需决定是否进位。
	den = 1u << (6 - sh);
	qb = (bhi << (32 - (6 - sh))) | (blo >> (6 - sh));
	rb = blo & (den - 1u);
	c = rb * ATS_T_DEN6 + rem;
	{
		u32 up = (c * 2u >= ATS_T_DEN6 * den) ? 1u : 0u;

		if (qb > 0x7FFFFFFFu - up) return 0;
		*out = (s32)(qb + up);
	}
	return 1;
}

/* 四元数和方向分量乘法；按“整数 32768 表示 1.0”的约定直接计算。 */
static s32 ats_mul_q15(s32 a, s32 b)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 m = ats_abs_u32(a) * ats_abs_u32(b);
	s32 q = (s32)((m + 16384u) >> 15);

	return neg ? -q : q;
}

/* 整数平方根，用于求加速度矢量和方向矢量的模长。 */
static u32 ats_isqrt(u32 x)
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

/* 0.01° 正弦多项式，输入 |ang|≤4500。 */
static int ats_sin_poly(int ang)
{
	int r = (ang * 5857) >> 10;
	int r2 = (r * r) >> 15;
	int r3 = (r2 * r) >> 15;
	int r5 = (r3 * r2) >> 15;

	return r - r3 / 6 + r5 / 120;
}

static int ats_cos_poly(int ang)
{
	int r = (ang * 5857) >> 10;
	int r2 = (r * r) >> 15;
	int r4 = (r2 * r2) >> 15;
	int r6 = (r4 * r2) >> 15;

	return ATS_ONE - r2 / 2 + r4 / 24 - r6 / 720;
}

static void ats_sincos_q15(int ang, int *s, int *c)
{
	int sign = 1;
	int ax = ang;
	int sn, cs;

	if (ax < 0) {
		sign = -1;
		ax = -ax;
	}
	if (ax > 9000) ax = 9000;
	if (ax <= 4500) {
		sn = ats_sin_poly(ax);
		cs = ats_cos_poly(ax);
	} else {
		int y = 9000 - ax;

		sn = ats_cos_poly(y);
		cs = ats_sin_poly(y);
	}
	*s = sign * sn;
	*c = cs;
}

/* 0.01° 全 360° sin/cos。 */
static void ats_sincos_full(int ang, int *s, int *c)
{
	int sin_sign = 1;
	int cos_sign = 1;

	if (ang < 0) {
		sin_sign = -1;
		ang = -ang;
	}
	if (ang > 18000) ang = 18000;
	if (ang > 9000) {
		ang = 18000 - ang;
		cos_sign = -1;
	}
	ats_sincos_q15(ang, s, c);
	*s *= sin_sign;
	*c *= cos_sign;
}

/* 将四元数归一化为单位四元数；零范数或数值异常时返回失败。 */
static u8 ats_qnorm(s32 q[4])
{
	u32 n2 = 0;
	u32 n;
	u8 i;

	for (i = 0; i < 4; i++) {
		u32 a = ats_abs_u32(q[i]);
		u32 sq = a * a;

		if (sq > 0xFFFFFFFFu - n2) return 0;
		n2 += sq;
	}
	n = ats_isqrt(n2);
	if (!n) return 0;
	for (i = 0; i < 4; i++) {
		s32 num = q[i] * ATS_ONE;
		s32 den = (s32)n;

		if (num >= 0) q[i] = (num + den / 2) / den;
		else q[i] = -(((-num) + den / 2) / den);
	}
	return 1;
}

/* 由期望旋转矩阵的三列构造单位四元数。 */
static u8 ats_q_from_matrix(s32 q[4], const s32 b1[3], const s32 b2[3],
							const s32 b3[3])
{
	s32 m00 = b1[0], m10 = b1[1], m20 = b1[2];
	s32 m01 = b2[0], m11 = b2[1], m21 = b2[2];
	s32 m02 = b3[0], m12 = b3[1], m22 = b3[2];
	s32 s[4];
	s32 qm[4] = { 0, 0, 0, 0 };
	int idx = 0;
	int i;

	// 每个分量对应 4 倍四元数分量的平方；正常姿态时各值非负。
	s[0] = ATS_ONE + m00 + m11 + m22;
	s[1] = ATS_ONE + m00 - m11 - m22;
	s[2] = ATS_ONE - m00 + m11 - m22;
	s[3] = ATS_ONE - m00 - m11 + m22;
	for (i = 0; i < 4; i++) {
		// R 由单位轴叉积构造，s_i=4q_i²≥0；舍入可能使接近零的分量为负，
		// 夹到 0 即可，不能让末位误差把有效姿态判成退化。
		if (s[i] < 0) s[i] = 0;
		if (s[i] > s[idx]) idx = i;
	}
	qm[idx] = (s32)ats_isqrt((u32)s[idx] * 8192u);
	if (qm[idx] == 0) return 0;

	switch (idx) {
	case 0:
		qm[1] = ats_round_div_s32((m21 - m12) * 8192, qm[0]);
		qm[2] = ats_round_div_s32((m02 - m20) * 8192, qm[0]);
		qm[3] = ats_round_div_s32((m10 - m01) * 8192, qm[0]);
		break;
	case 1:
		qm[0] = ats_round_div_s32((m21 - m12) * 8192, qm[1]);
		qm[2] = ats_round_div_s32((m01 + m10) * 8192, qm[1]);
		qm[3] = ats_round_div_s32((m02 + m20) * 8192, qm[1]);
		break;
	case 2:
		qm[0] = ats_round_div_s32((m02 - m20) * 8192, qm[2]);
		qm[1] = ats_round_div_s32((m01 + m10) * 8192, qm[2]);
		qm[3] = ats_round_div_s32((m12 + m21) * 8192, qm[2]);
		break;
	default:
		qm[0] = ats_round_div_s32((m10 - m01) * 8192, qm[3]);
		qm[1] = ats_round_div_s32((m02 + m20) * 8192, qm[3]);
		qm[2] = ats_round_div_s32((m12 + m21) * 8192, qm[3]);
		break;
	}
	for (i = 0; i < 4; i++) q[i] = qm[i];
	return ats_qnorm(q);
}

/* 将三维向量归一化为单位方向；零向量或缩放溢出时返回失败。 */
static u8 ats_normalize(const s32 v[3], s32 out[3])
{
	u32 m2 = 0;
	u32 n;
	int i;

	for (i = 0; i < 3; i++) {
		u32 a = ats_abs_u32(v[i]);
		u32 sq;

		if (a > 0xFFFFu) return 0;
		sq = a * a;
		if (sq > 0xFFFFFFFFu - m2) return 0;
		m2 += sq;
	}
	n = ats_isqrt(m2);
	if (!n) return 0;
	for (i = 0; i < 3; i++) {
		s32 num, t;

		if (!ats_mul32_checked(v[i], ATS_ONE, &num)) return 0;
		t = ats_round_div_s32(num, (s32)n);
		if (t > ATS_ONE || t < -ATS_ONE) return 0;
		out[i] = t;
	}
	return 1;
}

static void ats_zero(AttitudeThrustSetpointOutput *out)
{
	out->q_d[0] = ATS_ONE;
	out->q_d[1] = 0;
	out->q_d[2] = 0;
	out->q_d[3] = 0;
	out->T_d_q16 = 0;
	out->yaw_rate_ff_q10 = 0;
	out->valid = 0;
}

void AttitudeThrustSetpoint_Update(u8 mode,
								   const ManualSetpointOutput *msp,
								   const AltitudeMcPosControlOutput *alt,
								   AttitudeThrustSetpointOutput *out)
{
	s32 u[3];
	s32 sc[3];
	s32 b1[3], b2[3], b3[3];
	s32 heading_cross[3];
	s32 q_sol[4], T_sol, yaw_sol;
	u32 m2, max_abs, scaled_max;
	s32 norm_s;
	int scale_exp;
	int i;

	if (!out) return;
	ats_zero(out);
	if (!msp || !msp->valid || !msp->attitude_valid) return;

	// Stabilized：复制到局部量后统一写输出，不依赖垂向估计。
	if (mode == FLIGHT_MODE_STABILIZED) {
		for (i = 0; i < 4; i++) q_sol[i] = msp->q_d[i];
		T_sol = msp->T_d_q16;
		yaw_sol = msp->yaw_rate_d_q10;
		goto success;
	}
	if (mode != FLIGHT_MODE_ALTITUDE || !alt || !alt->valid) return;
	// ManualSetpoint 的航向按 0.01° 整数保存，超出 [-18000,18000] 不解释。
	if (msp->yaw_deg100 < -18000 || msp->yaw_deg100 > 18000) return;

	// 推力需要提供的加速度 u = 重力加速度 − 期望加速度。
	// a_D 由 Altitude 控制器给出，NED 向下为正。
	if (!ats_neg_checked(msp->a_n_d_q16, &u[0])
		|| !ats_neg_checked(msp->a_e_d_q16, &u[1])
		|| !ats_sub_checked(MODEL_GRAVITY_Q16, alt->a_altz_d_q16, &u[2])) {
		return;
	}
	// u_D=0 时 b3 在水平面内，机头只能竖直，航向无法定义。
	if (u[2] == 0) return;

	/*
	 * 三个加速度分量共用一个缩放指数 scale_exp，保持彼此比例不变。
	 * 加速度很小时放大以提高方向精度，很大时缩小以避免平方和溢出；
	 * 缩放后最大分量保持在 16384..32767。
	 */
	max_abs = ats_abs_u32(u[0]);
	if (ats_abs_u32(u[1]) > max_abs) max_abs = ats_abs_u32(u[1]);
	if (ats_abs_u32(u[2]) > max_abs) max_abs = ats_abs_u32(u[2]);
	scaled_max = max_abs;
	scale_exp = 0;
	while (scale_exp < 14 && scaled_max <= ATS_SCALED_HALF) {
		scaled_max <<= 1;
		scale_exp++;
	}
	while (scaled_max > ATS_SCALED_MAX && scale_exp > ATS_SCALE_MIN_EXP) {
		scaled_max >>= 1;
		scale_exp--;
	}
	for (i = 0; i < 3; i++) {
		if (scale_exp >= 0) {
			sc[i] = u[i] * (s32)(1u << scale_exp);
		} else {
			sc[i] = u[i] / (s32)(1u << (-scale_exp));
		}
	}
	m2 = 0;
	for (i = 0; i < 3; i++) {
		u32 a = ats_abs_u32(sc[i]);

		m2 += a * a;
	}
	norm_s = (s32)ats_isqrt(m2);
	if (norm_s == 0) return;

	// 总推力 = 整机质量 × 所需推力加速度的模长。
	// 必须用还原后的物理范数，不能把放大后的方向模长直接当推力。
	if (!ats_thrust_from_norm(norm_s, scale_exp, &T_sol)) return;

	// 期望机体 Z 轴 b3 = u/||u||。缩放不改变方向。
	for (i = 0; i < 3; i++) {
		s32 num;

		if (!ats_mul32_checked(sc[i], ATS_ONE, &num)) return;
		b3[i] = ats_round_div_s32(num, norm_s);
		if (b3[i] > ATS_ONE || b3[i] < -ATS_ONE) return;
	}

	// y_heading = [-sinψ, cosψ, 0]；b1 = normalize(y_heading × b3)。
	{
		int sy, cy;
		u32 h2;
		s32 hdot;

		ats_sincos_full(msp->yaw_deg100, &sy, &cy);
		heading_cross[0] = ats_mul_q15(cy, b3[2]);
		heading_cross[1] = ats_mul_q15(sy, b3[2]);
		heading_cross[2] = -ats_mul_q15(sy, b3[1])
						   - ats_mul_q15(cy, b3[0]);
		if (!ats_normalize(heading_cross, b1)) return;

		// 期望机体 Z 轴指向水平面以上时，原始叉积的机头水平投影反向；
		// 翻转机头轴，使其仍指向期望航向。
		if (b3[2] < 0) {
			b1[0] = -b1[0];
			b1[1] = -b1[1];
			b1[2] = -b1[2];
		}
		// 机头水平投影太短时，无法从定点噪声中可靠确定航向。
		h2 = (u32)(b1[0] * b1[0]) + (u32)(b1[1] * b1[1]);
		if (h2 < (u32)ATS_NOSE_H_MIN * (u32)ATS_NOSE_H_MIN) return;
		if (!ats_add_checked(ats_mul_q15(b1[0], cy),
							 ats_mul_q15(b1[1], sy), &hdot)
			|| hdot <= 0) {
			return;
		}
	}

	// b2 = b3 × b1；q_d 在局部量中解算，成功后统一写输出。
	b2[0] = ats_mul_q15(b3[1], b1[2]) - ats_mul_q15(b3[2], b1[1]);
	b2[1] = ats_mul_q15(b3[2], b1[0]) - ats_mul_q15(b3[0], b1[2]);
	b2[2] = ats_mul_q15(b3[0], b1[1]) - ats_mul_q15(b3[1], b1[0]);

	if (!ats_q_from_matrix(q_sol, b1, b2, b3)) return;
	yaw_sol = msp->yaw_rate_d_q10;

success:
	for (i = 0; i < 4; i++) out->q_d[i] = q_sol[i];
	out->T_d_q16 = T_sol;
	out->yaw_rate_ff_q10 = yaw_sol;
	out->valid = 1;
}
