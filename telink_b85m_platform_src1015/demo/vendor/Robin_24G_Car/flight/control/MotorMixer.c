/*
 * MotorMixer.c
 *
 * 手动油门换算 + 目标力矩到四路推力的固定权重退让分配。
 *
 * 输入：
 *   base_pwm    : 手动油门/K3 换算后的基础 PWM（约 60..340）
 *   tau_q20[3]  : roll/pitch/yaw 目标力矩，Q20 N·m
 *   priority_q15: 饱和退让权重 w，Q15；0=yaw 严格优先，32768=roll/pitch 优先
 *
 * 分配关系（单路推力，N）：
 *   b = K_F × u0²，总推力目标 4b
 *   r = s_rp  × τ_roll  / (2 × roll 力臂)
 *   p = s_rp  × τ_pitch / (2 × pitch 力臂)
 *   y = s_yaw × τ_yaw   / (4 × κ)
 *   front = b + p - y
 *   rear  = b - p - y
 *   left  = b + r + y
 *   right = b - r + y
 *
 * 未饱和时 s_rp=s_yaw=1。饱和时从 (1,1) 沿预设路径退让：
 *   s_rp  = max(0, 1 - (1-w)×t)
 *   s_yaw = max(0, 1 - w×t)
 * 第一段从 (1,1) 到任一比例首次到零的点，第二段从该点到 (0,0)。
 * 每段令 u∈[0,1]，按四路推力上下限求 u 的可行区间；先查第一段，取最早
 * 可行点；第一段无解才查第二段。执行次数固定，不做多边形裁剪或 J 最优解。
 *
 * 最后 PWM_i = round(sqrt(F_i / K_F))，保留 front/rear/left/right 通道映射。
 */
#include "MotorMixer.h"

/* 力矩分配前的安全上限，Q20 N·m；约 0.19 N·m，远高于四电机物理可达力矩。
 * 限幅只用于保证 32 位乘除不溢出，不改变正常饱和行为。 */
#define MOTOR_TAU_LIMIT_Q20 200000

// 对称限幅，避免中间量越界。
static int motor_clamp(int v, int lim)
{
	if (v > lim) {
		return lim;
	}
	if (v < -lim) {
		return -lim;
	}
	return v;
}

// 有符号右移舍入：value / 2^shift，四舍五入且远离零。
static s32 motor_round_shift(long long value, unsigned shift)
{
	long long half = 1LL << (shift - 1u);

	if (value >= 0) {
		return (s32)((value + half) >> shift);
	}
	return (s32)-(((-value) + half) >> shift);
}

// 32 位有符号除法舍入，分母为正。调用前保证分子不溢出 s32。
static s32 motor_round_div_s32(s32 num, s32 den)
{
	if (den <= 0) {
		return 0;
	}
	if (num >= 0) {
		return (num + den / 2) / den;
	}
	return -(((-num) + den / 2) / den);
}

// Q15 比例乘：value × s_q15 / 32768，四舍五入。
static s32 motor_mul_q15(s32 value, s32 s_q15)
{
	return motor_round_shift((long long)value * s_q15, 15u);
}

// Q15 线性插值：a + (b-a)×u/32768，四舍五入。
static s32 motor_lerp_q15(s32 a, s32 b, s32 u_q15)
{
	return a + motor_round_shift((long long)(b - a) * u_q15, 15u);
}

// 整数平方根，四舍五入到最近整数。输入为 PWM²，范围约 0..160000。
static int motor_isqrt_round(s32 value)
{
	s32 x;
	s32 res = 0;
	s32 bit = 1 << 30;

	if (value <= 0) {
		return 0;
	}
	x = value;
	while (bit > x) {
		bit >>= 2;
	}
	while (bit) {
		if (x >= res + bit) {
			x -= res + bit;
			res = (res >> 1) + bit;
		} else {
			res >>= 1;
		}
		bit >>= 2;
	}
	if ((long long)2 * value >= (long long)res * res
		+ (long long)(res + 1) * (res + 1)) {
		res++;
	}
	return res;
}

// 计算 num/den 的 Q15 边界。den 可正可负；ceil=1 取下界，ceil=0 取上界。
// 返回 0 表示该边界与 [0,1] 无交集；否则写回 [0,32768] 并返回 1。
// 只做 16 次定长移位减法，不调用 64 位除法运行库。
static int motor_ratio_q15(long long num, long long den, int ceil, s32 *out)
{
	s32 q = 0;
	int i;

	if (den == 0) {
		return 0;
	}
	if (den < 0) {
		num = -num;
		den = -den;
	}
	if (num < 0) {
		// 比例小于 0：下界夹到 0，上界无解。
		if (!ceil) {
			return 0;
		}
		*out = 0;
		return 1;
	}
	if (num == den) {
		*out = 32768;
		return 1;
	}
	if (num > den) {
		// 比例大于 1：上界夹到 1，下界无解。
		if (ceil) {
			return 0;
		}
		*out = 32768;
		return 1;
	}
	for (i = 0; i < 16; i++) {
		q <<= 1;
		num <<= 1;
		if (num >= den) {
			num -= den;
			q++;
		}
	}
	// q 是 Q16 向下取整商，num 是剩余余数。
	// 下界必须真正向上取整：q 为偶数时，只要余数非零也要进一档；
	// 上界继续向下取整，保证解落在可行区间内。
	if (ceil) {
		*out = (q >> 1) + (((q & 1) || num != 0) ? 1 : 0);
	} else {
		*out = q >> 1;
	}
	return 1;
}

// 手动油门 FB(±307) → 基础 PWM(60..340)；中心 190。
int MotorMixer_Thrust(int fb)
{
	int thrust = MOTOR_THR_MID
				 + (motor_clamp(fb, MOTOR_STICK_MAX) * MOTOR_THR_SPAN) / MOTOR_STICK_MAX;

	thrust = motor_clamp(thrust, MOTOR_THR_MAX);
	if (thrust < MOTOR_THR_MIN) {
		thrust = MOTOR_THR_MIN;
	}
	return thrust;
}

// 给定保留比例，计算四路推力（Q16 N）。
static void motor_thrusts(s32 b_q16, s32 r_q16, s32 p_q16, s32 y_q16,
						  s32 s_rp, s32 s_yaw, s32 f_q16[4])
{
	s32 r_s = motor_mul_q15(r_q16, s_rp);
	s32 p_s = motor_mul_q15(p_q16, s_rp);
	s32 y_s = motor_mul_q15(y_q16, s_yaw);

	f_q16[0] = b_q16 + p_s - y_s;
	f_q16[1] = b_q16 - p_s - y_s;
	f_q16[2] = b_q16 + r_s + y_s;
	f_q16[3] = b_q16 - r_s + y_s;
}

// 求一段参数 u∈[0,1] 内四路推力都合法的区间。
// 返回 1 表示有交集，并把最早/最晚可行 u 写回 Q15。
static int motor_segment_interval(const s32 f0[4], const s32 f1[4],
								  s32 *u_lo, s32 *u_hi)
{
	s32 lo = 0;
	s32 hi = 32768;
	int i;

	for (i = 0; i < 4; i++) {
		s32 d = f1[i] - f0[i];
		s32 l;
		s32 h;

		if (d > 0) {
			if (!motor_ratio_q15(MOTOR_THRUST_MIN_Q16 - f0[i], d, 1, &l)) {
				return 0;
			}
			if (!motor_ratio_q15(MOTOR_THRUST_MAX_Q16 - f0[i], d, 0, &h)) {
				return 0;
			}
		} else if (d < 0) {
			if (!motor_ratio_q15(MOTOR_THRUST_MAX_Q16 - f0[i], d, 1, &l)) {
				return 0;
			}
			if (!motor_ratio_q15(MOTOR_THRUST_MIN_Q16 - f0[i], d, 0, &h)) {
				return 0;
			}
		} else {
			if (f0[i] < MOTOR_THRUST_MIN_Q16
				|| f0[i] > MOTOR_THRUST_MAX_Q16) {
				return 0;
			}
			l = 0;
			h = 32768;
		}
		if (l > hi || h < lo) {
			return 0;
		}
		if (l > lo) {
			lo = l;
		}
		if (h < hi) {
			hi = h;
		}
	}
	*u_lo = lo;
	*u_hi = hi;
	return lo <= hi;
}

// 目标力矩 → 四路推力 → 四路 PWM。
void MotorMixer_Allocate(int base_pwm, const s32 tau_q20[3], int priority_q15,
						 MotorMixerOutput *out)
{
	s32 b_q16;
	s32 r_q16;
	s32 p_q16;
	s32 y_q16;
	s32 f0[4];
	s32 f1[4];
	s32 s_rp = 32768;
	s32 s_yaw = 32768;
	s32 srp1;
	s32 syaw1;
	s32 u_lo;
	s32 u_hi;
	s32 u_q15 = 0;
	int limited = 0;
	int segment = 0;
	int found = 0;
	int i;

	if (!out) {
		return;
	}
	if (base_pwm < MOTOR_PWM_MIN_RUN) {
		base_pwm = MOTOR_PWM_MIN_RUN;
	} else if (base_pwm > MOTOR_PWM_MAX) {
		base_pwm = MOTOR_PWM_MAX;
	}
	if (priority_q15 < 0) {
		priority_q15 = 0;
	} else if (priority_q15 > 32768) {
		priority_q15 = 32768;
	}

	b_q16 = (s32)(((long long)MODEL_K_PWM_Q30 * base_pwm * base_pwm
				   + 8192LL) >> 14);

	// 力矩 → 单路推力需求；τ 为 Q20，力臂/κ 为 Q16。
	// 先把 τ 限到安全上限，保证 τ×2048 在 32 位内。
	{
		s32 tr = tau_q20[0];
		s32 tp = tau_q20[1];
		s32 ty = tau_q20[2];

		if (tr > MOTOR_TAU_LIMIT_Q20) tr = MOTOR_TAU_LIMIT_Q20;
		else if (tr < -MOTOR_TAU_LIMIT_Q20) tr = -MOTOR_TAU_LIMIT_Q20;
		if (tp > MOTOR_TAU_LIMIT_Q20) tp = MOTOR_TAU_LIMIT_Q20;
		else if (tp < -MOTOR_TAU_LIMIT_Q20) tp = -MOTOR_TAU_LIMIT_Q20;
		if (ty > MOTOR_TAU_LIMIT_Q20) ty = MOTOR_TAU_LIMIT_Q20;
		else if (ty < -MOTOR_TAU_LIMIT_Q20) ty = -MOTOR_TAU_LIMIT_Q20;
		r_q16 = motor_round_div_s32(tr * 2048, MODEL_ARM_ROLL_Q16);
		p_q16 = motor_round_div_s32(tp * 2048, MODEL_ARM_PITCH_Q16);
		y_q16 = motor_round_div_s32(ty * 1024, MODEL_KAPPA_Q16);
	}

	// 先判断全量输出是否可行。
	motor_thrusts(b_q16, r_q16, p_q16, y_q16, 32768, 32768, f0);
	for (i = 0; i < 4; i++) {
		if (f0[i] < MOTOR_THRUST_MIN_Q16
			|| f0[i] > MOTOR_THRUST_MAX_Q16) {
			break;
		}
	}
	if (i == 4) {
		found = 1;
	} else {
		limited = 1;
		// 第一段终点：先到零的保留比例。
		if (priority_q15 >= 16384) {
			syaw1 = 0;
			if (priority_q15 == 32768) {
				srp1 = 32768;
			} else {
				srp1 = motor_round_div_s32(
					(2 * priority_q15 - 32768) * 32768, priority_q15);
			}
		} else {
			srp1 = 0;
			syaw1 = motor_round_div_s32(
				(32768 - 2 * priority_q15) * 32768,
				32768 - priority_q15);
		}
		if (srp1 < 0) srp1 = 0;
		else if (srp1 > 32768) srp1 = 32768;
		if (syaw1 < 0) syaw1 = 0;
		else if (syaw1 > 32768) syaw1 = 32768;

		// 第一段：(1,1) → (srp1,syaw1)。
		motor_thrusts(b_q16, r_q16, p_q16, y_q16, 32768, 32768, f0);
		motor_thrusts(b_q16, r_q16, p_q16, y_q16, srp1, syaw1, f1);
		if (motor_segment_interval(f0, f1, &u_lo, &u_hi)) {
			u_q15 = u_lo;
			s_rp = motor_lerp_q15(32768, srp1, u_q15);
			s_yaw = motor_lerp_q15(32768, syaw1, u_q15);
			segment = 1;
			found = 1;
		} else {
			// 第二段：(srp1,syaw1) → (0,0)。
			motor_thrusts(b_q16, r_q16, p_q16, y_q16, srp1, syaw1, f0);
			motor_thrusts(b_q16, r_q16, p_q16, y_q16, 0, 0, f1);
			if (motor_segment_interval(f0, f1, &u_lo, &u_hi)) {
				u_q15 = u_lo;
				s_rp = motor_lerp_q15(srp1, 0, u_q15);
				s_yaw = motor_lerp_q15(syaw1, 0, u_q15);
				segment = 2;
				found = 1;
			}
		}
		if (!found) {
			// (0,0) 时四路都等于 b，理论上一定可行；保留安全回退。
			s_rp = 0;
			s_yaw = 0;
			segment = 2;
		}
	}

	if (s_rp < 0) s_rp = 0;
	else if (s_rp > 32768) s_rp = 32768;
	if (s_yaw < 0) s_yaw = 0;
	else if (s_yaw > 32768) s_yaw = 32768;

	// 保存取整前推力，供守恒/量化诊断；PWM 使用末端夹紧后的副本。
	motor_thrusts(b_q16, r_q16, p_q16, y_q16, s_rp, s_yaw, f0);
	for (i = 0; i < 4; i++) {
		s32 f_use = f0[i];
		s32 pwm_sq;
		int pwm;

		if (f_use < MOTOR_THRUST_MIN_Q16) {
			f_use = MOTOR_THRUST_MIN_Q16;
		} else if (f_use > MOTOR_THRUST_MAX_Q16) {
			f_use = MOTOR_THRUST_MAX_Q16;
		}
		pwm_sq = motor_round_div_s32(f_use * 16384,
									 (s32)MODEL_K_PWM_Q30);
		pwm = motor_isqrt_round(pwm_sq);
		if (pwm < MOTOR_PWM_MIN_RUN) {
			pwm = MOTOR_PWM_MIN_RUN;
		} else if (pwm > MOTOR_PWM_MAX) {
			pwm = MOTOR_PWM_MAX;
		}
		switch (i) {
		case 0: out->front = (unsigned short)pwm; break;
		case 1: out->rear = (unsigned short)pwm; break;
		case 2: out->left = (unsigned short)pwm; break;
		default: out->right = (unsigned short)pwm; break;
		}
		out->thrust_q16[i] = f0[i];
	}
	out->s_rp_q15 = (unsigned short)s_rp;
	out->s_yaw_q15 = (unsigned short)s_yaw;
	out->limited = (unsigned char)limited;
	out->segment = (unsigned char)segment;
}
