/*
 * MotorPwmSetpoint.c
 *
 * 四路目标推力 → 四路 PWM 占空比计数。
 *
 * 单路推力模型：
 *   F = k_pwm × PWM²
 *   PWM = sqrt(F / k_pwm)，取最近整数
 * 其中 F 单位 N，PWM 是 400 周期的占空比计数；200 表示 50%，
 * 400 表示 100%，45 是电机可连续运行的最小计数。
 * 最近整数由 F 与 k_pwm×(p+0.5)² 比较决定，避免平方值先取整
 * 造成边界处少 1 个 PWM 计数。
 *
 * 控制分配给出的四路目标推力顺序为前、后、左、右，单位 N。
 * 每路独立换算；负推力、低于最小运行值或超过上限只影响该路 PWM，
 * 其余三路照常换算。原始目标推力保存在 thrust_q16 供诊断。
 *
 * 总推力为 0 时四路 PWM 强制清零；分配结果无效、电机模型非法或
 * 换算失败时同样清零，不能沿用上一拍输出。
 */
#include "MotorPwmSetpoint.h"
#include "model.h"

#define PWM_THRUST_SHIFT    14      // 推力整数 → PWM² 的换算比例 16384

static u8 pwm_prod_u32(u32 a, u32 b, u32 *lo, u32 *hi)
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
	return 1;
}

/*
 * 计算 PWM² 的整数部分 q=floor(thrust×16384/k_pwm) 和余数 r。
 * 完整乘积用低/高两个 32 位字保存，避免中间回绕。
 */
static u8 pwm_square_parts(s32 thrust, s32 k_pwm, s32 *q_out, s32 *r_out)
{
	u32 lo, hi, rem = 0, qlo = 0, qhi = 0;
	u32 den;
	int i;

	if (thrust < 0 || k_pwm <= 0) return 0;
	pwm_prod_u32((u32)thrust, 1u << PWM_THRUST_SHIFT, &lo, &hi);
	den = (u32)k_pwm;
	for (i = 63; i >= 0; i--) {
		u32 bit = (i >= 32) ? ((hi >> (i - 32)) & 1u)
							: ((lo >> i) & 1u);

		rem = (rem << 1) | bit;
		if (rem >= den) {
			rem -= den;
			if (i >= 32) qhi |= 1u << (i - 32);
			else qlo |= 1u << i;
		}
	}
	if (qhi != 0u || qlo > 0x7FFFFFFFu) return 0;
	*q_out = (s32)qlo;
	*r_out = (s32)rem;
	return 1;
}

/* 整数平方根向下取整，输入为 PWM 计数的平方。 */
static s32 pwm_isqrt_floor(s32 value)
{
	s32 x;
	s32 res = 0;
	s32 bit = 1 << 30;

	if (value <= 0) return 0;
	x = value;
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

/*
 * 直接取最近的整数 PWM：先取 q=floor(F×16384/k) 的整数平方根 p，
 * 再比较 Q 与 (p+0.5)²。等价判断：
 *   q > p²+p              → 必进位；
 *   q == p²+p 且 4r ≥ k   → 进位。
 */
static u8 pwm_nearest_from_thrust(s32 thrust, s32 k_pwm, s32 *out)
{
	s32 q, r, p, base;

	if (!pwm_square_parts(thrust, k_pwm, &q, &r)) return 0;
	p = pwm_isqrt_floor(q);
	base = p * p + p;
	if (q > base) {
		p++;
	} else if (q == base) {
		s32 quarter = k_pwm / 4 + ((k_pwm % 4) ? 1 : 0);

		if (r >= quarter) p++;
	}
	*out = p;
	return 1;
}

s32 MotorPwmSetpoint_ThrustToPwm(s32 thrust_q16)
{
	s32 k_pwm = (s32)MODEL_K_PWM_Q30;
	s32 p;

	if (thrust_q16 <= 0 || k_pwm <= 0) return 0;
	if (thrust_q16 > MOTOR_THRUST_MAX_Q16) return MOTOR_PWM_MAX;
	if (!pwm_nearest_from_thrust(thrust_q16, k_pwm, &p)) return 0;
	if (p < MOTOR_PWM_MIN_RUN) p = MOTOR_PWM_MIN_RUN;
	else if (p > MOTOR_PWM_MAX) p = MOTOR_PWM_MAX;
	return p;
}

static void pwm_zero(MotorMixerOutput *out, u8 limited)
{
	out->front = 0;
	out->rear = 0;
	out->left = 0;
	out->right = 0;
	out->limited = limited;
	out->thrust_q16[0] = 0;
	out->thrust_q16[1] = 0;
	out->thrust_q16[2] = 0;
	out->thrust_q16[3] = 0;
}

u8 MotorPwmSetpoint_Update(const ControlAllocatorOutput *alloc,
						   s32 total_q16, MotorMixerOutput *out)
{
	s32 k_pwm = (s32)MODEL_K_PWM_Q30;
	unsigned short pwm[4];
	u8 limited = 0;
	int i;

	if (!out) return 0;
	pwm_zero(out, 1);
	if (!alloc || !alloc->valid) return 0;

	// 分配器请求先原样保存，即使随后被限幅也不改诊断值。
	for (i = 0; i < 4; i++) out->thrust_q16[i] = alloc->thrust_q16[i];

	if (k_pwm <= 0) return 0;  // 电机模型非法

	// 总推力为零时，姿态力矩不能驱动电机；请求非零则标记限幅。
	if (total_q16 == 0) {
		for (i = 0; i < 4; i++) {
			if (alloc->thrust_q16[i] != 0) limited = 1;
		}
		out->limited = limited;
		return 1;
	}
	if (total_q16 < 0) return 0;

	for (i = 0; i < 4; i++) {
		s32 f = alloc->thrust_q16[i];
		s32 p;

		if (f == 0) {
			pwm[i] = 0;
			continue;
		}
		if (f < 0) {
			pwm[i] = 0;
			limited = 1;
			continue;
		}
		// 超过单路模型上限时直接取最大 PWM，避免极大推力进入乘法。
		if (f > MOTOR_THRUST_MAX_Q16) {
			pwm[i] = MOTOR_PWM_MAX;
			limited = 1;
			continue;
		}
		if (!pwm_nearest_from_thrust(f, k_pwm, &p)) {
			pwm_zero(out, 1);
			return 0;
		}
		if (p < MOTOR_PWM_MIN_RUN) {
			p = MOTOR_PWM_MIN_RUN;
			limited = 1;
		} else if (p > MOTOR_PWM_MAX) {
			p = MOTOR_PWM_MAX;
			limited = 1;
		}
		pwm[i] = (unsigned short)p;
	}

	out->front = pwm[0];
	out->rear = pwm[1];
	out->left = pwm[2];
	out->right = pwm[3];
	out->limited = limited;
	return 1;
}
