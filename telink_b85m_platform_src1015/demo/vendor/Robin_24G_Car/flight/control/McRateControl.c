/*
 * McRateControl.c
 *
 * 机体角速度 PID。输入/输出轴序均为横滚、俯仰、偏航。
 *
 *   采样间隔 = 采样 tick 数 / 时钟频率，单位 s
 *   角速度误差 = 期望角速度 − 实测角速度，单位 rad/s
 *   角速度误差积分 = 上次积分 + 角速度误差 × 采样间隔，单位 rad
 *   期望角加速度 = Kp × 角速度误差 + Ki × 积分
 *                  − Kd × 实测角速度变化率，单位 rad/s²
 *   目标力矩 = 该轴转动惯量 × 期望角加速度，单位 N·m
 *
 * Kp 单位 s⁻¹、Ki 单位 s⁻²、Kd 无量纲，均在构建期换成整数。
 * 积分未启用或对应增益为零时跳过该项。
 * 全程不使用 64 位类型或浮点。
 */
#include "McRateControl.h"
#include "FastDivide.h"
#include "FlightConfig.h"
#include "FlightTuning.h"
#include "model.h"
#include "McControlTuning.h"

#define RATE_S32_MAX   2147483647
#define RATE_S32_MIN   (-2147483647 - 1)
#define RATE_ONE_Q16   65536

static const s32 s_rate_kp_q16[3] = {
	MC_RATE_KP_ROLL_Q16, MC_RATE_KP_PITCH_Q16, MC_RATE_KP_YAW_Q16
};
static const s32 s_rate_ki_q16[3] = {
	MC_RATE_KI_ROLL_Q16, MC_RATE_KI_PITCH_Q16, MC_RATE_KI_YAW_Q16
};
static const s32 s_rate_kd_q16[3] = {
	MC_RATE_KD_ROLL_Q16, MC_RATE_KD_PITCH_Q16, MC_RATE_KD_YAW_Q16
};
static const s32 s_inertia_q20[3] = {
	MODEL_INERTIA_ROLL_Q20, MODEL_INERTIA_PITCH_Q20, MODEL_INERTIA_YAW_Q20
};

static u32 rate_abs_u32(s32 v)
{
	return (v < 0) ? ((u32)(-(v + 1)) + 1u) : (u32)v;
}

static u8 rate_add_checked(s32 a, s32 b, s32 *out)
{
	if (b > 0 && a > RATE_S32_MAX - b) return 0;
	if (b < 0 && a < RATE_S32_MIN - b) return 0;
	*out = a + b;
	return 1;
}

static u8 rate_sub_checked(s32 a, s32 b, s32 *out)
{
	if (b < 0 && a > RATE_S32_MAX + b) return 0;
	if (b > 0 && a < RATE_S32_MIN + b) return 0;
	*out = a - b;
	return 1;
}

static u8 rate_neg_checked(s32 a, s32 *out)
{
	if (a == RATE_S32_MIN) return 0;
	*out = -a;
	return 1;
}

/* 16 位分段计算 32×32 无符号乘积。 */
static void rate_prod_u32(u32 a, u32 b, u32 *lo, u32 *hi)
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

/* 64 位无符号数除以 32 位无符号数，返回商和余数。 */
static u8 rate_div64(u32 lo, u32 hi, u32 den,
					 u32 *qlo_out, u32 *qhi_out, u32 *rem_out)
{
	u32 rem = 0, qlo = 0, qhi = 0;


	if (den == 0u) return 0;
	// Q16 增益和 Q10 惯量换算的分母为二次幂，跨字移位并保留精确余数。
	if (den == RATE_ONE_Q16 || den == 1024u) {
		u32 shift = den == RATE_ONE_Q16 ? 16u : 10u;
		*qlo_out = (lo >> shift) | (hi << (32u - shift));
		*qhi_out = hi >> shift;
		*rem_out = lo & (den - 1u);
		return 1;
	}
	// 积分增量通常小于一个计数，此时只需保留余数。
	if (!hi && lo < den) {
		*qlo_out = *qhi_out = 0;
		*rem_out = lo;
		return 1;
	}
	fast_div_words(lo, hi, den, &qlo, &qhi, &rem);
	*qlo_out = qlo;
	*qhi_out = qhi;
	*rem_out = rem;
	return 1;
}

/* 计算 a×b/den 并四舍五入，den>0；完整乘积用两个 32 位字保存。 */
static u8 rate_mul_div_round(s32 a, s32 b, s32 den, s32 *out)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 lo, hi, rem, qlo, qhi, half;

	if (den <= 0) return 0;
	if (!a || !b) { *out = 0; return 1; }
	rate_prod_u32(rate_abs_u32(a), rate_abs_u32(b), &lo, &hi);
	if (!rate_div64(lo, hi, (u32)den, &qlo, &qhi, &rem)) return 0;
	half = (u32)den / 2u + ((u32)den & 1u);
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
		*out = (qlo == 0x80000000u) ? RATE_S32_MIN : -(s32)qlo;
	} else {
		*out = (s32)qlo;
	}
	return 1;
}

/*
 * a×b/den 的截断商和余数（den>0，b≥0）。余数按绝对值返回，
 * 商带符号，供角速度误差积分保留不足一个整数单位的增量。
 */
static u8 rate_mul_div_parts(s32 a, s32 b, s32 den,
							 s32 *q_out, u32 *rem_out, u8 *neg_out)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 lo, hi, rem, qlo, qhi;

	if (den <= 0 || b < 0) return 0;
	rate_prod_u32(rate_abs_u32(a), (u32)b, &lo, &hi);
	if (!rate_div64(lo, hi, (u32)den, &qlo, &qhi, &rem)) return 0;
	if (qhi != 0u || qlo > 0x7FFFFFFFu) return 0;
	*q_out = neg ? -(s32)qlo : (s32)qlo;
	*rem_out = rem;
	*neg_out = neg;
	return 1;
}

/*
 * 单轴 PID，返回期望角加速度、下一拍积分整数和积分余数。
 * 没有上一拍实测角速度时微分项为零，仍正常计算 P 和 I。
 */
static u8 rate_axis(s32 omega_d, s32 omega, s32 dt_ticks,
					s32 kp, s32 ki, s32 kd,
					s32 i_prev, s32 i_rem_prev,
					u8 have_prev, s32 omega_prev,
					s32 *i_next, s32 *i_rem_next, s32 *alpha)
{
	s32 e, p_term, sum;

	if (!rate_sub_checked(omega_d, omega, &e)) return 0;
	if (!rate_mul_div_round(kp, e, RATE_ONE_Q16, &p_term)) return 0;
	sum = p_term;

	if (ki != 0) {
		s32 inc, i_new, i_term, rem_total, rem_signed, carry = 0;
		u32 rem_abs;
		u8 neg;

		// 角速度误差 × 实际采样间隔，保留不足一个整数单位的余数。
		if (!rate_mul_div_parts(e, dt_ticks, CLOCK_SYS_CLOCK_HZ,
								&inc, &rem_abs, &neg)) {
			return 0;
		}
		rem_signed = neg ? -(s32)rem_abs : (s32)rem_abs;
		if (!rate_add_checked(i_rem_prev, rem_signed, &rem_total)) return 0;
		if (rem_total >= CLOCK_SYS_CLOCK_HZ) {
			rem_total -= CLOCK_SYS_CLOCK_HZ;
			carry = 1;
		} else if (rem_total <= -CLOCK_SYS_CLOCK_HZ) {
			rem_total += CLOCK_SYS_CLOCK_HZ;
			carry = -1;
		}
		if (!rate_add_checked(i_prev, inc, &i_new)
			|| !rate_add_checked(i_new, carry, &i_new)
			|| !rate_mul_div_round(ki, i_new, RATE_ONE_Q16, &i_term)
			|| !rate_add_checked(sum, i_term, &sum)) {
			return 0;
		}
		*i_next = i_new;
		*i_rem_next = rem_total;
	} else {
		*i_next = 0;
		*i_rem_next = 0;
	}

	if (kd != 0 && have_prev) {
		s32 dv, rate, d_term, d_signed;

		// 实测角速度变化量除以采样间隔，得到实测角加速度。
		if (!rate_sub_checked(omega, omega_prev, &dv)
			|| !rate_mul_div_round(dv, CLOCK_SYS_CLOCK_HZ,
								   dt_ticks, &rate)
			|| !rate_mul_div_round(kd, rate, RATE_ONE_Q16, &d_term)
			|| !rate_neg_checked(d_term, &d_signed)
			|| !rate_add_checked(sum, d_signed, &sum)) {
			return 0;
		}
	}

	*alpha = sum;
	return 1;
}

static void rate_zero_out(McRateControlOutput *out)
{
	out->tau_q20[0] = 0;
	out->tau_q20[1] = 0;
	out->tau_q20[2] = 0;
	out->valid = 0;
}

static void rate_reset(McRateControlState *s, u8 mode)
{
	s->i_q10[0] = 0;
	s->i_q10[1] = 0;
	s->i_q10[2] = 0;
	s->i_rem[0] = 0;
	s->i_rem[1] = 0;
	s->i_rem[2] = 0;
	s->gyro_prev_q10[0] = 0;
	s->gyro_prev_q10[1] = 0;
	s->gyro_prev_q10[2] = 0;
	s->have_prev = 0;
	s->last_mode = mode;
}

void McRateControl_Init(McRateControlState *s)
{
	if (s) rate_reset(s, 0xFFu);
}

void McRateControl_Update(McRateControlState *s, u8 mode, u8 armed, u8 integrate,
						  const s32 omega_d_q10[3], u8 omega_valid,
						  const s32 gyro_q10[3], u32 dt_ticks,
						  u8 new_sample, McRateControlOutput *out)
{
	s32 alpha[3], tau[3], i_next[3], i_rem_next[3];
	u32 dt_limit;
	int i;

	if (!out) return;
	rate_zero_out(out);
	if (!s) return;

	dt_limit = (u32)C_ATT_MAX_UPDATE_DT_100US * FLIGHT_TICKS_PER_100US;
	if (!armed || !omega_valid || !new_sample || !omega_d_q10
		|| !gyro_q10 || dt_ticks == 0u || dt_ticks > dt_limit) {
		rate_reset(s, mode);
		return;
	}
	if (s->last_mode != mode) rate_reset(s, mode);

	for (i = 0; i < 3; i++) {
		if (!rate_axis(omega_d_q10[i], gyro_q10[i], (s32)dt_ticks,
					   s_rate_kp_q16[i], integrate ? s_rate_ki_q16[i] : 0,
					   s_rate_kd_q16[i], s->i_q10[i], s->i_rem[i],
					   s->have_prev, s->gyro_prev_q10[i],
					   &i_next[i], &i_rem_next[i], &alpha[i])) {
			goto invalid;
		}
		if (!rate_mul_div_round(s_inertia_q20[i], alpha[i], 1024,
								&tau[i])) {
			goto invalid;
		}
	}

	// 三轴全部成功后才同时提交状态和输出。
	for (i = 0; i < 3; i++) {
		s->i_q10[i] = i_next[i];
		s->i_rem[i] = i_rem_next[i];
		s->gyro_prev_q10[i] = gyro_q10[i];
		out->tau_q20[i] = tau[i];
	}
	s->have_prev = 1;
	s->last_mode = mode;
	out->valid = 1;
	return;

invalid:
	rate_reset(s, mode);
	rate_zero_out(out);
}
