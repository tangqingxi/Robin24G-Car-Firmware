/*
 * Altitude_mc_pos_control.c
 *
 * Altitude 垂向 P–PID 控制器。
 *
 * 坐标系与单位：
 *   - NED：z 向下为正；z=-h，v_D=-v_up，a_altz 向下为正；
 *   - z、v_D、a_altz 均为 Q16（1 LSB = 1/65536）；
 *   - dt 使用本拍实际 tick 间隔，换成以 100 µs 为 1 个计数的整数。
 *
 * 输入限幅只发生在遥控杆量端（ManualSetpoint）：横滚/俯仰单位圆、
 * 油门杆量先限幅再映射垂速。本模块不对目标垂速、P/I/D 分量、积分
 * 状态或加速度输出做限幅，也不做输出饱和积分冻结。
 *
 * 所有乘加都做 32 位可表示性检查；某拍结果无法用 s32/Q16 表示时，
 * 该拍输出标为无效并清空积分/微分历史，禁止回绕或边界值冒充结果。
 */
#include "Altitude_mc_pos_control.h"
#include "FlightConfig.h"
#include "FlightTuning.h"
#include "AltitudeMcPosControlTuning.h"

#define ALT_S32_MAX     2147483647
#define ALT_S32_MIN     (-2147483647 - 1)

static u32 alt_abs_u32(s32 v)
{
	return (v < 0) ? ((u32)(-(v + 1)) + 1u) : (u32)v;
}

/* 有符号 32 位加法；溢出返回 0。 */
static u8 alt_add_checked(s32 a, s32 b, s32 *out)
{
	if (b > 0 && a > ALT_S32_MAX - b) return 0;
	if (b < 0 && a < ALT_S32_MIN - b) return 0;
	*out = a + b;
	return 1;
}

/* 有符号 32 位减法；溢出返回 0。 */
static u8 alt_sub_checked(s32 a, s32 b, s32 *out)
{
	if (b < 0 && a > ALT_S32_MAX + b) return 0;
	if (b > 0 && a < ALT_S32_MIN + b) return 0;
	*out = a - b;
	return 1;
}

static u8 alt_neg_checked(s32 a, s32 *out)
{
	if (a == ALT_S32_MIN) return 0;
	*out = -a;
	return 1;
}

/* 32×32 无符号乘积拆成低/高 32 位，不使用 64 位类型。 */
static void alt_prod_u32(u32 a, u32 b, u32 *lo, u32 *hi)
{
	u32 a0 = a & 0xFFFFu, a1 = a >> 16;
	u32 b0 = b & 0xFFFFu, b1 = b >> 16;
	u32 p0 = a0 * b0;
	u32 p1 = a0 * b1;
	u32 p2 = a1 * b0;
	u32 p3 = a1 * b1;
	u32 l = p0;
	u32 h = 0;
	u32 t;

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

/* 绝对值 32×32 乘积；高 32 位必须为 0，否则结果无法用 s32 表示。 */
static u8 alt_mul32_checked(s32 a, s32 b, s32 *out)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 lo, hi, mag;

	alt_prod_u32(alt_abs_u32(a), alt_abs_u32(b), &lo, &hi);
	if (hi != 0) return 0;
	mag = lo;
	if (!neg && mag > 0x7FFFFFFFu) return 0;
	if (neg && mag > 0x80000000u) return 0;
	if (neg) {
		if (mag == 0x80000000u) *out = ALT_S32_MIN;
		else *out = -(s32)mag;
	} else {
		*out = (s32)mag;
	}
	return 1;
}

/* Q16×Q16 → Q16，先按绝对值计算 (a×b)>>16，再还原符号。
 * 中间乘积用 16 位分段；结果超过 s32 时返回 0。 */
static u8 alt_mul_q16_checked(s32 a, s32 b, s32 *out)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 lo, hi, t, mag;

	alt_prod_u32(alt_abs_u32(a), alt_abs_u32(b), &lo, &hi);
	// 四舍五入：绝对值乘积加 0x8000 再右移 16。
	t = lo + 0x8000u;
	if (t < lo) hi++;
	if (hi >> 16) return 0;
	mag = (hi << 16) | (t >> 16);
	if (!neg && mag > 0x7FFFFFFFu) return 0;
	if (neg && mag > 0x80000000u) return 0;
	if (neg) {
		if (mag == 0x80000000u) *out = ALT_S32_MIN;
		else *out = -(s32)mag;
	} else {
		*out = (s32)mag;
	}
	return 1;
}

/* (a×b)/den 的有符号 32 位检查；den>0。 */
static u8 alt_mul_div_checked(s32 a, s32 b, s32 den, s32 *out)
{
	s32 q, r, t1, t2;

	if (den <= 0) return 0;
	q = a / den;
	r = a % den;
	if (!alt_mul32_checked(q, b, &t1)) return 0;
	if (!alt_mul32_checked(r, b, &t2)) return 0;
	t2 /= den;
	return alt_add_checked(t1, t2, out);
}

/* u32 tick 间隔 → 100 µs 计数（1 计数=0.1 ms）；四舍五入，超 s32 返回 0。 */
static u8 alt_dt_100us(u32 dt_ticks, s32 *out)
{
	u32 unit = FLIGHT_TICKS_PER_100US;
	u32 q, r;

	if (unit == 0) return 0;
	q = dt_ticks / unit;
	r = dt_ticks % unit;
	if (q > 0x7FFFFFFFu) return 0;
	if (r * 2u >= unit) q++;
	if (q == 0) return 0;
	*out = (s32)q;
	return 1;
}

/* 三项 Q16 加法，任一步溢出返回 0。 */
static u8 alt_add3_checked(s32 a, s32 b, s32 c, s32 *out)
{
	s32 t;

	return alt_add_checked(a, b, &t) && alt_add_checked(t, c, out);
}

/*
 * 有符号 Q16×Q16 乘积拆成 Q16 整数部分和 16 位小数余数。
 * 输入乘积可超过 s32；只要 (a×b)>>16 可表示就返回成功。
 * q16 对应物理量整数部分，frac 单位为 1/65536 个 Q16 LSB。
 */
static u8 alt_mul_to_q16_frac(s32 a, s32 b, s32 *q16, s32 *frac)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 lo, hi, q, f;
	s32 out;

	alt_prod_u32(alt_abs_u32(a), alt_abs_u32(b), &lo, &hi);
	if (hi >> 16) return 0;  // 结果整数部分超过 32 位
	q = (hi << 16) | (lo >> 16);
	f = lo & 0xFFFFu;
	if (!neg && q > 0x7FFFFFFFu) return 0;
	if (neg && (q > 0x80000000u
				|| (q == 0x80000000u && f != 0u))) return 0;
	if (neg) {
		if (q == 0x80000000u) out = ALT_S32_MIN;
		else out = -(s32)q;
	} else {
		out = (s32)q;
	}
	*q16 = out;
	// 小数余数带符号：负数乘积不能只保留幅值，否则 I/D 方向会反。
	*frac = neg ? -(s32)f : (s32)f;
	return 1;
}

/*
 * 积分单拍更新：I[k] = I[k-1] + Ki × e_v × dt。
 * 把 Ki×e_v 拆成 Q16 整数 rate 和 16 位小数 frac；
 * 增量先按 Q16 整数部分累加，再把 (B%10000)×65536 + frac×dt
 * 存入 i_rem。i_rem 的单位是 1/(65536×10000) 个 Q16 LSB。
 * dt 单位是 100 µs 计数；i_q16 单位是 Q16 m/s²。
 */
static u8 alt_integral_step(AltitudeMcPosControlState *s, s32 e_v,
							s32 dt_100us, s32 *i_next)
{
	s32 rate, q, r, a, b, inc, rem, rem_part;
	s32 rem_frac, rem_total, carry;
	s32 frac;

	if (!alt_mul_to_q16_frac(ALT_KVI_Q16, e_v, &rate, &frac)) return 0;
	q = rate / 10000;
	r = rate % 10000;
	if (!alt_mul32_checked(q, dt_100us, &a)
		|| !alt_mul32_checked(r, dt_100us, &b)
		|| !alt_mul32_checked(b % 10000, 65536, &rem_part)
		|| !alt_mul32_checked((s32)frac, dt_100us, &rem_frac)
		|| !alt_add_checked(rem_part, rem_frac, &rem)
		|| !alt_add_checked(s->i_rem, rem, &rem_total)) {
		return 0;
	}
	if (!alt_add_checked(a, b / 10000, &inc)) return 0;
	carry = rem_total / 655360000;  // 65536 × 10000
	s->i_rem = rem_total - carry * 655360000;
	if (!alt_add_checked(s->i_q16, inc, i_next)
		|| !alt_add_checked(*i_next, carry, i_next)) {
		return 0;
	}
	return 1;
}

/*
 * 微分单拍更新：D = -Kd × (v_D[k] - v_D[k-1]) / dt。
 * Kd×Δv 先拆成 Q16 整数 rate 和 16 位小数 frac，分别除以 dt 后再合并，
 * 避免“余数×10000”先溢出。首个有效拍只记录垂速，D=0。
 * dt 单位是 100 µs 计数；D 单位是 Q16 m/s²。
 */
static u8 alt_derivative_step(AltitudeMcPosControlState *s, s32 vd,
							  s32 dt_100us, s32 *d_term)
{
	s32 dv, rate, main_part, extra_part, den, ddiv;
	s32 frac;

	if (!s->have_prev) {
		s->v_prev_q16 = vd;
		s->have_prev = 1;
		*d_term = 0;
		return 1;
	}
	if (!alt_sub_checked(vd, s->v_prev_q16, &dv)
		|| !alt_mul_to_q16_frac(ALT_KVD_Q16, dv, &rate, &frac)
		|| !alt_mul_div_checked(rate, 10000, dt_100us, &main_part)
		|| !alt_mul32_checked(65536, dt_100us, &den)
		|| !alt_mul_div_checked((s32)frac, 10000, den, &extra_part)
		|| !alt_add_checked(main_part, extra_part, &ddiv)
		|| !alt_neg_checked(ddiv, d_term)) {
		return 0;
	}
	s->v_prev_q16 = vd;
	return 1;
}

/* 选择目标垂速：优先锁高高度 P 环，否则用离中杆量垂速。 */
static u8 alt_target_vd(const ManualSetpointOutput *sp, s32 z, s32 *vcmd)
{
	if (sp->z_ref_valid) {
		s32 dz;

		if (!alt_sub_checked(sp->z_ref_q16, z, &dz)
			|| !alt_mul_q16_checked(ALT_KZ_Q16, dz, vcmd)) {
			return 0;
		}
		return 1;
	}
	if (sp->vz_valid) {
		*vcmd = sp->vz_d_q16;
		return 1;
	}
	return 0;
}

/* 检查失败统一跳到 invalid 清理，避免每个公式后重复写重置代码。 */
#define ALT_TRY(expr) do { if (!(expr)) goto invalid; } while (0)

static void alt_reset(AltitudeMcPosControlState *s, AltitudeMcPosControlOutput *out)
{
	s->i_q16 = 0;
	s->i_rem = 0;
	s->v_prev_q16 = 0;
	s->have_prev = 0;
	out->a_altz_d_q16 = 0;
	out->vz_d_q16 = 0;
	out->valid = 0;
}

void AltitudeMcPosControl_Init(AltitudeMcPosControlState *s)
{
	s->i_q16 = 0;
	s->i_rem = 0;
	s->v_prev_q16 = 0;
	s->have_prev = 0;
}

/*
 * 单拍执行顺序：
 *   1) 检查模式和输入；不满足则清状态并返回 valid=0；
 *   2) dt_ticks 换成 100 µs 计数（5 ms 对应 50）；
 *   3) 气压估计 h/v_up 转 NED：z=-h，v_D=-v_up；
 *   4) 选目标垂速：锁高时走高度 P 环，否则用离中杆量垂速；
 *   5) 计算 e_v、P，更新实测垂速差分得到 D，按实际 dt 累加 I；
 *   6) P+I+D 检查可表示后写入 a_altz_d_q16，同时回写目标垂速。
 */
void AltitudeMcPosControl_Update(AltitudeMcPosControlState *s,
								 u8 altitude_mode,
								 const ManualSetpointOutput *sp,
								 s32 h_q16, s32 v_up_q16, u8 vert_valid,
								 u32 dt_ticks,
								 AltitudeMcPosControlOutput *out)
{
	s32 z, vd, vcmd, e, p_term, i_next, d_term, sum;
	s32 dt_100us;

	if (!out) return;
	if (!s) {
		out->a_altz_d_q16 = 0;
		out->vz_d_q16 = 0;
		out->valid = 0;
		return;
	}
	if (!altitude_mode || !sp || !sp->valid || !vert_valid) {
		alt_reset(s, out);
		return;
	}
	ALT_TRY(alt_dt_100us(dt_ticks, &dt_100us));

	// z = -h，v_D = -v_up；输入向上为正，内部 NED 向下为正。
	ALT_TRY(alt_neg_checked(h_q16, &z));
	ALT_TRY(alt_neg_checked(v_up_q16, &vd));

	// 目标垂速：锁高时 v_D,d = K_z × (z_ref-z)，否则直接用杆量垂速。
	ALT_TRY(alt_target_vd(sp, z, &vcmd));
	out->vz_d_q16 = vcmd;

	// e_v = v_D,d - v_D。
	ALT_TRY(alt_sub_checked(vcmd, vd, &e));

	// P = K_vp × e_v。
	ALT_TRY(alt_mul_q16_checked(ALT_KVP_Q16, e, &p_term));

	// D = -K_vd × Δv_D / dt；首拍只建立历史。
	ALT_TRY(alt_derivative_step(s, vd, dt_100us, &d_term));

	// I = I_prev + K_vi × e_v × dt；保留跨拍余数。
	ALT_TRY(alt_integral_step(s, e, dt_100us, &i_next));

	// a_altz_d = P + I + D；不夹 P/I/D、积分状态或输出。
	ALT_TRY(alt_add3_checked(p_term, i_next, d_term, &sum));
	s->i_q16 = i_next;
	out->a_altz_d_q16 = sum;
	out->valid = 1;
	return;

invalid:
	alt_reset(s, out);
}
