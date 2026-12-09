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
	s32 z, vd, vcmd, e, p_term, i_next, d_term, dv, sum;
	s32 dt_100us;
	u8 use_height;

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
	if (!alt_dt_100us(dt_ticks, &dt_100us)) {
		alt_reset(s, out);
		return;
	}

	/* 边界只转换一次：气压估计 h/v_up 向上为正，内部 NED 向下为正。 */
	if (!alt_neg_checked(h_q16, &z)
		|| !alt_neg_checked(v_up_q16, &vd)) {
		alt_reset(s, out);
		return;
	}

	use_height = sp->z_ref_valid ? 1u : 0u;
	if (use_height) {
		s32 dz;

		// z_ref_q16 是 ManualSetpoint 锁存时写入的 -h，已经是 NED Q16 m；
		// 当前 z=-h_q16 也是 NED Q16 m。二者相减得到
		// dz=z_ref-z（Q16 m），向下为正：目标在下方时 dz>0。
		if (!alt_sub_checked(sp->z_ref_q16, z, &dz)) {
			alt_reset(s, out);
			return;
		}
		// v_D,d = K_z × (z_ref - z)，K_z 为 Q16 1/s。
		if (!alt_mul_q16_checked(ALT_KZ_Q16, dz, &vcmd)) {
			alt_reset(s, out);
			return;
		}
	} else if (sp->vz_valid) {
		// 离中路径：直接采用 ManualSetpoint 的 NED 垂速给定，不做限幅。
		vcmd = sp->vz_d_q16;
	} else {
		alt_reset(s, out);
		return;
	}
	out->vz_d_q16 = vcmd;

	// e_v = v_D,d - v_D，单位 Q16 m/s。
	if (!alt_sub_checked(vcmd, vd, &e)) {
		alt_reset(s, out);
		return;
	}
	// P = K_vp × e_v，K_vp 为 Q16 1/s。
	if (!alt_mul_q16_checked(ALT_KVP_Q16, e, &p_term)) {
		alt_reset(s, out);
		return;
	}

	// D = -K_vd × Δv_D / dt。
	// 先保留 K_vd×Δv 的 Q32 乘积，除以实际 dt 后再转换 Q16；
	// 首个有效拍只初始化历史，D 为零。
	if (!s->have_prev) {
		s->v_prev_q16 = vd;
		s->have_prev = 1;
		d_term = 0;
	} else {
		s32 prod, den, ddiv;

		if (!alt_sub_checked(vd, s->v_prev_q16, &dv)
			|| !alt_mul32_checked(ALT_KVD_Q16, dv, &prod)
			|| !alt_mul32_checked(65536, (s32)dt_100us, &den)
			|| !alt_mul_div_checked(prod, 10000, den, &ddiv)
			|| !alt_neg_checked(ddiv, &d_term)) {
			alt_reset(s, out);
			return;
		}
		s->v_prev_q16 = vd;
	}

	// I 每拍增加 K_vi × e_v × dt。积分增量在 Q16 下可能小于 1 LSB，
	// 因此保留跨拍余数：
	//   rate_num = K_vi(Q16) × e_v(Q16)，Q32；
	//   increment = rate_num × dt_100us / (65536 × 10000)。
	// 先拆 rate_num/10000 与余数，避免 Q32×dt 溢出；
	// i_rem 的单位是 1/(65536×10000) 个 Q16 LSB。
	{
		s32 rate_num, q, r, a, b, inc, rem, rem_part;
		s32 rem_total, carry;

		if (!alt_mul32_checked(ALT_KVI_Q16, e, &rate_num)) {
			alt_reset(s, out);
			return;
		}
		q = rate_num / 10000;
		r = rate_num % 10000;
		if (!alt_mul32_checked(q, (s32)dt_100us, &a)
			|| !alt_mul32_checked(r, (s32)dt_100us, &b)) {
			alt_reset(s, out);
			return;
		}
		inc = a / 65536;
		rem_part = (a % 65536) * 10000;
		if (!alt_add_checked(rem_part, b, &rem)
			|| !alt_add_checked(s->i_rem, rem, &rem_total)) {
			alt_reset(s, out);
			return;
		}
		carry = rem_total / 655360000;  // 65536 × 10000
		s->i_rem = rem_total - carry * 655360000;
		if (!alt_add_checked(s->i_q16, inc, &i_next)
			|| !alt_add_checked(i_next, carry, &i_next)) {
			alt_reset(s, out);
			return;
		}
	}

	// 三项直接相加，不夹 P/I/D、不夹积分状态、不夹输出。
	if (!alt_add_checked(p_term, i_next, &sum)
		|| !alt_add_checked(sum, d_term, &sum)) {
		alt_reset(s, out);
		return;
	}
	s->i_q16 = i_next;
	out->a_altz_d_q16 = sum;
	out->valid = 1;
}
