/*
 * MotorMixer.c
 *
 * 手动油门映射与四路 PWM 输出类型。
 *
 * 控制分配已迁移到 ControlAllocator：本文件只保留手动油门到总推力的
 * 映射、总推力到共同 PWM/等效油门的反解，以及 MotorMixerOutput 类型。
 * 四路 PWM 计数周期为 400，即 100% 占空比；0 由安全门直接写入。
 */
#include "MotorMixer.h"
#include "MotorPwmSetpoint.h"

// 对称限幅：把 v 限制在 [-lim, +lim]。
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

static u32 motor_abs_u32(s32 v)
{
	return (v < 0) ? ((u32)(-(v + 1)) + 1u) : (u32)v;
}

static u8 motor_add_checked(s32 a, s32 b, s32 *out)
{
	if (b > 0 && a > 2147483647 - b) return 0;
	if (b < 0 && a < (-2147483647 - 1) - b) return 0;
	*out = a + b;
	return 1;
}

/* 16 位分段计算 32×32 无符号乘积。 */
static void motor_prod_u32(u32 a, u32 b, u32 *lo, u32 *hi)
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

/* a×b/den 的向零截断商，den>0；完整乘积用两个 32 位字保存。 */
static u8 motor_mul_div_trunc(s32 a, s32 b, s32 den, s32 *out)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 lo, hi, rem = 0, qlo = 0, qhi = 0;
	u32 den_u;
	int i;

	if (den <= 0) return 0;
	motor_prod_u32(motor_abs_u32(a), motor_abs_u32(b), &lo, &hi);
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

// 手动油门原始计数 fb（±307）→ 基础 PWM 计数：中位 190、伸缩 ±140；
// 公式端点 50..330，再夹到 60..340，因此实际输出 60..330。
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

// 手动油门原始计数 → 四路总推力 T：以中位为分段节点，
// 下拉最低杆 T=0，中位 T=m×g，上推最高杆 T=四路 PWM 上限总推力；
// 两段各自线性，最后夹到 0..T_max。
s32 MotorMixer_ManualThrustQ16(int fb)
{
	s32 s = motor_clamp(fb, MOTOR_STICK_MAX);
	s32 delta = (s <= 0) ? MOTOR_HOVER_THRUST_Q16
						 : (MOTOR_TOTAL_MAX_Q16 - MOTOR_HOVER_THRUST_Q16);
	s32 part, t;

	// 先做“杆量 × 推力差 / 满杆量”的分段乘除，避免大质量配置时
	// 杆量×推力差超过 32 位。向零取整，符号随杆量。
	if (!motor_mul_div_trunc(s, delta, MOTOR_STICK_MAX, &part)
		|| !motor_add_checked(MOTOR_HOVER_THRUST_Q16, part, &t)) {
		return (s > 0) ? MOTOR_TOTAL_MAX_Q16 : 0;
	}
	if (t < 0) t = 0;
	if (t > MOTOR_TOTAL_MAX_Q16) t = MOTOR_TOTAL_MAX_Q16;
	return t;
}

// 总推力 → 单路共同 PWM 计数：先取 T/4，再复用 PWM 模块的单路
// 推力换算；零推力返回 0，达到执行器总上限直接返回最大 PWM。
s32 MotorMixer_CommonPwmFromTotalQ16(s32 total_q16)
{
	s32 common;
	s32 pwm;

	if (total_q16 <= 0) {
		return 0;
	}
	if (total_q16 >= MOTOR_TOTAL_MAX_Q16) {
		return MOTOR_PWM_MAX;
	}
	common = total_q16 / 4;
	if (common <= 0) {
		return MOTOR_PWM_MIN_RUN;
	}
	pwm = MotorPwmSetpoint_ThrustToPwm(common);
	if (pwm < MOTOR_PWM_MIN_RUN) {
		pwm = MOTOR_PWM_MIN_RUN;
	} else if (pwm > MOTOR_PWM_MAX) {
		pwm = MOTOR_PWM_MAX;
	}
	return pwm;
}

// 总推力 → 等效手动油门：返回值以 1/256 个杆量计数为单位
// （整数/256 = 杆量计数，例如 76800 表示 +300）；以中位为节点分段反解。
s32 MotorMixer_ThrottleQ8FromTotalQ16(s32 total_q16)
{
	s32 hover = MOTOR_HOVER_THRUST_Q16;
	s32 max = MOTOR_TOTAL_MAX_Q16;
	s32 num;
	s32 den;
	s32 q;
	s32 r;

	if (total_q16 <= 0) {
		return -(s32)MOTOR_STICK_MAX * 256;
	}
	if (total_q16 >= max) {
		return (s32)MOTOR_STICK_MAX * 256;
	}
	if (total_q16 <= hover) {
		// 下半段：T = mg + s×mg/307，s 为负。
		num = total_q16 * MOTOR_STICK_MAX;
		den = hover;
		q = num / den;
		r = num % den;
		return (q - MOTOR_STICK_MAX) * 256
			   + (r * 256 + den / 2) / den;
	}
	// 上半段：T = mg + s×(Tmax−mg)/307。
	num = (total_q16 - hover) * MOTOR_STICK_MAX;
	den = max - hover;
	q = num / den;
	r = num % den;
	return q * 256 + (r * 256 + den / 2) / den;
}
