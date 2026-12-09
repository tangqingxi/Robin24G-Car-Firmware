/*
 * MotorMixer.c
 *
 * 手动油门换算 + 目标力矩直接分配到四路推力。
 *
 * 输入：
 *   base_pwm : 手动油门/K3 换算后的基础 PWM（约 60..340）
 *   tau_q20  : roll/pitch/yaw 目标力矩，Q20 N·m
 *
 * 分配关系（单路推力，N）：
 *   b = K_F × u0²，总推力参考 4b
 *   r = τ_roll  / (2 × roll 力臂)
 *   p = τ_pitch / (2 × pitch 力臂)
 *   y = τ_yaw   / (4 × κ)
 *   front = b + p - y
 *   rear  = b - p - y
 *   left  = b + r + y
 *   right = b - r + y
 *
 * 三轴不做优先级、统一缩放或补偿性重分配；每路先夹到电机运行推力边界，
 * 再 PWM = round(sqrt(F / K_F))。负推力请求先被夹到物理下限再开方。
 * 单路或多路碰限时，实际总推力和力矩可能偏离请求，这是本版的明确取舍。
 */
#include "MotorMixer.h"

/* 力矩分配前的安全上限，Q20 N·m；约 0.19 N·m，远高于四电机物理可达力矩。
 * 限幅只用于保证 32 位乘除不溢出。 */
#define MOTOR_TAU_LIMIT_Q20 200000

// 对称限幅。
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
	// PWM² 范围约 0..160000；用 32 位无符号比较，避免 __muldi3。
	if (2u * (u32)value >= (u32)res * (u32)res
		+ (u32)(res + 1) * (u32)(res + 1)) {
		res++;
	}
	return res;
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

// 单路 PWM → 推力估算，Q16 N；只用于诊断日志。
s32 MotorMixer_ThrustFromPwmQ16(int pwm)
{
	s32 k_pwm = (s32)MODEL_K_PWM_Q30;

	if (pwm <= 0) {
		return 0;
	}
	if (pwm > MOTOR_PWM_MAX) {
		pwm = MOTOR_PWM_MAX;
	}
	return (k_pwm * pwm * pwm + 8192) >> 14;
}

// 基础 PWM（旧接口）→ 四路等效总推力，Q16 N。
s32 MotorMixer_TotalFromPwmQ16(int base_pwm)
{
	if (base_pwm < MOTOR_PWM_MIN_RUN) {
		base_pwm = MOTOR_PWM_MIN_RUN;
	} else if (base_pwm > MOTOR_PWM_MAX) {
		base_pwm = MOTOR_PWM_MAX;
	}
	return 4 * MotorMixer_ThrustFromPwmQ16(base_pwm);
}

// 手动油门 → 总推力：最低 0、中位 mg、最高四路 PWM 上限总推力。
s32 MotorMixer_ManualThrustQ16(int fb)
{
	s32 s = motor_clamp(fb, MOTOR_STICK_MAX);
	s32 t;

	if (s <= 0) {
		t = MOTOR_HOVER_THRUST_Q16
			+ (s * MOTOR_HOVER_THRUST_Q16) / MOTOR_STICK_MAX;
	} else {
		t = MOTOR_HOVER_THRUST_Q16
			+ (s * (MOTOR_TOTAL_MAX_Q16 - MOTOR_HOVER_THRUST_Q16))
			  / MOTOR_STICK_MAX;
	}
	if (t < 0) t = 0;
	if (t > MOTOR_TOTAL_MAX_Q16) t = MOTOR_TOTAL_MAX_Q16;
	return t;
}

// 总推力 → 单路共同 PWM；与 AllocateThrust 的 T/4 开方路径一致。
s32 MotorMixer_CommonPwmFromTotalQ16(s32 total_q16)
{
	s32 common;
	s32 pwm_sq;
	s32 pwm;

	if (total_q16 <= 0) {
		return 0;
	}
	common = total_q16 / 4;
	pwm_sq = motor_round_div_s32(common * 16384, (s32)MODEL_K_PWM_Q30);
	pwm = motor_isqrt_round(pwm_sq);
	if (pwm < MOTOR_PWM_MIN_RUN) {
		pwm = MOTOR_PWM_MIN_RUN;
	} else if (pwm > MOTOR_PWM_MAX) {
		pwm = MOTOR_PWM_MAX;
	}
	return pwm;
}

// 总推力 → 等效手动油门 Q8；中位为节点分段反解，保留 1/256 杆量。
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

// 总推力 + 三轴力矩 → 四路 PWM。
void MotorMixer_AllocateThrust(s32 total_q16, const s32 tau_q20[3],
							   MotorMixerOutput *out)
{
	s32 common_q16;
	s32 r_q16;
	s32 p_q16;
	s32 y_q16;
	s32 f_q16[4];
	s32 tr;
	s32 tp;
	s32 ty;
	int limited = 0;
	int i;

	if (!out) {
		return;
	}
	if (total_q16 <= 0) {
		// 手动最低杆的总推力为 0：四路实际 0，姿态误差不产生电机输出。
		out->front = 0;
		out->rear = 0;
		out->left = 0;
		out->right = 0;
		out->limited = 1;
		for (i = 0; i < 4; i++) {
			out->thrust_q16[i] = 0;
		}
		return;
	}

	common_q16 = total_q16 / 4;

	// 力矩 → 单路推力；τ 为 Q20，力臂/κ 为 Q16。
	tr = motor_clamp(tau_q20[0], MOTOR_TAU_LIMIT_Q20);
	tp = motor_clamp(tau_q20[1], MOTOR_TAU_LIMIT_Q20);
	ty = motor_clamp(tau_q20[2], MOTOR_TAU_LIMIT_Q20);
	r_q16 = motor_round_div_s32(tr * 2048, MODEL_ARM_ROLL_Q16);
	p_q16 = motor_round_div_s32(tp * 2048, MODEL_ARM_PITCH_Q16);
	y_q16 = motor_round_div_s32(ty * 1024, MODEL_KAPPA_Q16);

	// 四路请求推力：前、后、左、右。
	f_q16[0] = common_q16 + p_q16 - y_q16;
	f_q16[1] = common_q16 - p_q16 - y_q16;
	f_q16[2] = common_q16 + r_q16 + y_q16;
	f_q16[3] = common_q16 - r_q16 + y_q16;

	for (i = 0; i < 4; i++) {
		s32 f_use = f_q16[i];
		s32 pwm_sq;
		int pwm;

		// 单路负推力或过小请求先夹到物理下限，再开方。
		if (f_use < MOTOR_THRUST_MIN_Q16) {
			f_use = MOTOR_THRUST_MIN_Q16;
			limited = 1;
		} else if (f_use > MOTOR_THRUST_MAX_Q16) {
			f_use = MOTOR_THRUST_MAX_Q16;
			limited = 1;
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
		// 保存直接解算出的请求推力，便于诊断是否碰限。
		out->thrust_q16[i] = f_q16[i];
	}
	out->limited = (unsigned char)limited;
}

// 旧基础 PWM 入口：换算等效总推力后走正式入口。
void MotorMixer_Allocate(int base_pwm, const s32 tau_q20[3],
						 MotorMixerOutput *out)
{
	MotorMixer_AllocateThrust(MotorMixer_TotalFromPwmQ16(base_pwm),
							  tau_q20, out);
}
