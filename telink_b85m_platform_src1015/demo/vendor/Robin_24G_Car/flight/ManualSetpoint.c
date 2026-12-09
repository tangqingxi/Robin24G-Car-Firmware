/*
 * ManualSetpoint.c
 *
 * 手动给定模块：把遥控杆量、姿态估计和垂向估计转换成后续控制器
 * 可以直接读取的给定。本文件不执行任何闭环控制，也不驱动电机。
 *
 * Stabilized：
 *   - 横滚/俯仰杆量先按二维向量长度限到单位圆；
 *   - 倾斜旋转向量 = alpha_max × [s_roll, -s_pitch, 0]；
 *   - q_tilt 由旋转向量轴角构造，q_d = q_yaw ⊗ q_tilt；
 *   - 输出 q_d（Q15）、总推力 T_d（Q16 N）和世界竖直轴偏航角速度。
 *
 * Altitude：
 *   - 横滚/俯仰给水平加速度 a_N/a_E（Q16 m/s²）；
 *   - 油门离中给 NED 垂速给定，中位先零垂速制动，低速后锁高；
 *   - 输出水平加速度、垂速给定/锁高参考及有效标志。
 *
 * 两种模式共用偏航逻辑：打杆时用当拍估计航向并输出偏航角速度；
 * 回中首个有效姿态拍锁存估计航向，之后保持。失联、姿态无效或模式
 * 切换都会清除旧航向参考，重新从当拍估计航向建立。
 */
#include "ManualSetpoint.h"
#include "FlightConfig.h"
#include "FlightTuning.h"
#include "MotorMixer.h"

#define MS_Q15_ONE       32768
#define MS_HALF_DEG100   9000
/* mm/s → Q16 m/s，编译期常量；500 mm/s 最大乘积约 3.3e7。 */
#define MS_VZ_UP_Q16 	((s32)(((s32)FLIGHT_ALT_VZ_UP_MM_S * 65536 + 500) / 1000))
#define MS_VZ_DOWN_Q16 	((s32)(((s32)FLIGHT_ALT_VZ_DOWN_MM_S * 65536 + 500) / 1000))
#define MS_LOCK_VZ_Q16 	((s32)(((s32)FLIGHT_ALT_LOCK_VZ_MM_S * 65536 + 500) / 1000))

/* 对称舍入除法，den>0；负数先取绝对值，避免 TC32 的负数右移偏置。 */
static s32 ms_round_div_s32(s32 num, s32 den)
{
	if (den <= 0) return 0;
	if (num >= 0) return (num + den / 2) / den;
	return -(((-num) + den / 2) / den);
}

static u32 ms_abs_u32(s32 v)
{
	return (v < 0) ? ((u32)(-(v + 1)) + 1u) : (u32)v;
}

/* 32 位整数平方根，输入为 Q15 杆量平方和，最大 2^31。 */
static u32 ms_isqrt(u32 x)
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

/* Q15 对称舍入乘法：|a|、|b|≤32768。
 * 平方后最大 2^30，加 2^14 舍入仍小于 u32；负数只取绝对值后还原符号。 */
static s32 ms_mul_q15(s32 a, s32 b)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 m = ms_abs_u32(a) * ms_abs_u32(b);
	s32 q = (s32)((m + 16384u) >> 15);

	return neg ? -q : q;
}

/*
 * s32(Q16 等) × Q15 定点乘法，结果为 (a×b)>>15。
 * 拆成高 16 位和低 16 位，避免 32×32 中间量溢出；不使用 64 位乘法。
 * 用于把 Q16 加速度按 Q15 cos/sin 旋转到 NED。
 * 本文件调用时 |a|≤最大加速度 Q16（默认约 3.71e5，最大配置约 6.4e5），
 * |b|≤32768；拆分后 hi<<1 与 lo>>15 的和仍远小于 s32。
 */
static s32 ms_mul_q15_s32(s32 a, s32 b)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 au = ms_abs_u32(a);
	u32 bu = ms_abs_u32(b);
	u32 hi = (au >> 16) * bu;
	u32 lo = (au & 0xFFFFu) * bu;
	s32 q = (s32)((hi << 1) + (lo >> 15));

	return neg ? -q : q;
}

/*
 * Q10 加速度系数 × Q15 杆量 → Q25，再对称舍入右移 9 位得到 Q16。
 * 最大配置按 45° 时 Q10 约 10042、Q15 杆量 32768：
 *   10042 × 32768 = 3.29e8，仍在 s32 内；
 * 若直接用 Q16 系数（约 6.4e5）乘 Q15 满杆会超过 s32。
 */
static s32 ms_mul_q25_to_q16(s32 a_q10, s32 b_q15)
{
	s32 p = a_q10 * b_q15;

	return ms_round_div_s32(p, 512);  // Q25 >> 9 = Q16
}

/* Q15 四元数乘法；每一项先对称舍入，再做加减，避免未缩放乘积累加。
 * 归一化输入的每个乘积 ≤32768，四项和 ≤131072，远小于 s32。 */
static void ms_qmul(s32 out[4], const s32 a[4], const s32 b[4])
{
	s32 w = ms_mul_q15(a[0], b[0]) - ms_mul_q15(a[1], b[1])
			- ms_mul_q15(a[2], b[2]) - ms_mul_q15(a[3], b[3]);
	s32 x = ms_mul_q15(a[0], b[1]) + ms_mul_q15(a[1], b[0])
			+ ms_mul_q15(a[2], b[3]) - ms_mul_q15(a[3], b[2]);
	s32 y = ms_mul_q15(a[0], b[2]) - ms_mul_q15(a[1], b[3])
			+ ms_mul_q15(a[2], b[0]) + ms_mul_q15(a[3], b[1]);
	s32 z = ms_mul_q15(a[0], b[3]) + ms_mul_q15(a[1], b[2])
			- ms_mul_q15(a[2], b[1]) + ms_mul_q15(a[3], b[0]);

	out[0] = w;
	out[1] = x;
	out[2] = y;
	out[3] = z;
}

/* 0.01° 正弦多项式，输入 |ang|≤4500（45°）。 */
static int ms_sin_poly(int ang)
{
	int r = (ang * 5857) >> 10;
	int r2 = (r * r) >> 15;
	int r3 = (r2 * r) >> 15;
	int r5 = (r3 * r2) >> 15;

	return r - r3 / 6 + r5 / 120;
}

static int ms_cos_poly(int ang)
{
	int r = (ang * 5857) >> 10;
	int r2 = (r * r) >> 15;
	int r4 = (r2 * r2) >> 15;
	int r6 = (r4 * r2) >> 15;

	return MS_Q15_ONE - r2 / 2 + r4 / 24 - r6 / 720;
}

/* 0.01° 全象限 sin/cos，输入限制在 ±9000（±90°）。 */
static void ms_sincos_q15(int ang, int *s, int *c)
{
	int sign = 1;
	int ax = ang;
	int sn, cs;

	if (ax < 0) {
		sign = -1;
		ax = -ax;
	}
	if (ax > MS_HALF_DEG100) ax = MS_HALF_DEG100;
	if (ax <= 4500) {
		sn = ms_sin_poly(ax);
		cs = ms_cos_poly(ax);
	} else {
		int y = MS_HALF_DEG100 - ax;

		sn = ms_cos_poly(y);
		cs = ms_sin_poly(y);
	}
	*s = sign * sn;
	*c = cs;
}

/* 0.01° 全 360° sin/cos；用于按估计航向把机体水平加速度转到 NED。 */
static void ms_sincos_full(int ang, int *s, int *c)
{
	int sin_sign = 1;
	int cos_sign = 1;

	if (ang < 0) {
		sin_sign = -1;
		ang = -ang;
	}
	if (ang > 18000) ang = 18000;
	if (ang > 9000) {
		// sin(180°−x)=sin(x)，cos(180°−x)=−cos(x)
		ang = 18000 - ang;
		cos_sign = -1;
	}
	ms_sincos_q15(ang, s, c);
	*s *= sin_sign;
	*c *= cos_sign;
}

/* 由 0.01° 航向构造 q_z；输入先按 ±18000 环绕。 */
static void ms_q_yaw(s32 q[4], int yaw_deg100)
{
	int s, c;

	while (yaw_deg100 > 18000) yaw_deg100 -= 36000;
	while (yaw_deg100 < -18000) yaw_deg100 += 36000;
	ms_sincos_q15(yaw_deg100 / 2, &s, &c);
	q[0] = c;
	q[1] = 0;
	q[2] = 0;
	q[3] = s;
}

/*
 * 横滚/俯仰二维杆量限到单位圆，保持方向。
 * 输出 s_roll/s_pitch 为 Q15，右滚/前推为正。
 */
static void ms_limit_stick(const int cmd[4], s32 *s_roll, s32 *s_pitch)
{
	s32 roll = cmd[3];
	s32 pitch = cmd[2];
	u32 m2;
	u32 mag;

	if (roll > MOTOR_STICK_MAX) roll = MOTOR_STICK_MAX;
	else if (roll < -MOTOR_STICK_MAX) roll = -MOTOR_STICK_MAX;
	if (pitch > MOTOR_STICK_MAX) pitch = MOTOR_STICK_MAX;
	else if (pitch < -MOTOR_STICK_MAX) pitch = -MOTOR_STICK_MAX;

	// 先限原始杆量到 ±307，再乘 32768 除以 307；Q15 分量必须用 s32。
	*s_roll = ms_round_div_s32(roll * MS_Q15_ONE, MOTOR_STICK_MAX);
	*s_pitch = ms_round_div_s32(pitch * MS_Q15_ONE, MOTOR_STICK_MAX);
	// 双满杆时每轴 32768，平方和正好 2^31，必须用 u32 承载。
	{
		u32 ar = ms_abs_u32(*s_roll);
		u32 ap = ms_abs_u32(*s_pitch);

		m2 = ar * ar + ap * ap;
	}
	if (m2 <= (u32)MS_Q15_ONE * (u32)MS_Q15_ONE) {
		return;
	}
	// 斜打超过单位圆：按模长等比缩放，方向不变；零向量不进入除法。
	mag = ms_isqrt(m2);
	if (mag == 0) return;
	*s_roll = ms_round_div_s32(*s_roll * MS_Q15_ONE, (s32)mag);
	*s_pitch = ms_round_div_s32(*s_pitch * MS_Q15_ONE, (s32)mag);
}

/*
 * 旋转向量 [s_roll, -s_pitch, 0] 构造倾斜四元数。
 * 俯仰取负：遥控前推为正，但机体系绕 +Y 的正旋转对应抬头方向，
 * 因此用 -s_pitch 让前推得到低头加速的倾斜目标。
 */
static void ms_tilt_quat(s32 q[4], s32 s_roll, s32 s_pitch)
{
	u32 ar = ms_abs_u32(s_roll);
	u32 ap = ms_abs_u32(s_pitch);
	u32 m2 = ar * ar + ap * ap;
	u32 mag = ms_isqrt(m2);
	s32 axis_x, axis_y;
	int theta, half, sh, ch;

	if (mag == 0) {
		q[0] = MS_Q15_ONE;
		q[1] = 0;
		q[2] = 0;
		q[3] = 0;
		return;
	}
	if (mag > (u32)MS_Q15_ONE) mag = MS_Q15_ONE;
	axis_x = ms_round_div_s32(s_roll * MS_Q15_ONE, (s32)mag);
	axis_y = ms_round_div_s32(-s_pitch * MS_Q15_ONE, (s32)mag);
	// 倾斜角 = alpha_max × 二维杆量模长。
	// mag≤32768，最大配置 45° 时乘积约 1.47e8，仍在 s32 内。
	theta = (FLIGHT_MAX_TILT_DEG100 * (s32)mag) / MS_Q15_ONE;
	half = theta / 2;
	ms_sincos_q15(half, &sh, &ch);
	q[0] = ch;
	q[1] = ms_mul_q15(axis_x, sh);
	q[2] = ms_mul_q15(axis_y, sh);
	q[3] = 0;
}

static void ms_output_zero(ManualSetpointOutput *out, u8 mode)
{
	out->valid = 0;
	out->mode = mode;
	out->attitude_valid = 0;
	out->yaw_lock_valid = 0;
	out->z_ref_valid = 0;
	out->vz_valid = 0;
	out->q_d[0] = MS_Q15_ONE;
	out->q_d[1] = 0;
	out->q_d[2] = 0;
	out->q_d[3] = 0;
	out->T_d_q16 = 0;
	out->yaw_deg100 = 0;
	out->yaw_rate_d_q10 = 0;
	out->a_n_d_q16 = 0;
	out->a_e_d_q16 = 0;
	out->vz_d_q16 = 0;
	out->z_ref_q16 = 0;
}

void ManualSetpoint_Init(ManualSetpointState *s)
{
	s->last_mode = 0xFFu;
	s->yaw_ref_valid = 0;
	s->yaw_lock_valid = 0;
	s->alt_hold_valid = 0;
	s->yaw_deg100 = 0;
	s->z_ref_q16 = 0;
	// Altitude 水平加速度上限由唯一最大倾角派生：
	// tan = sin/cos（Q15），a_limit = g×tan（Q16），再转 Q10。
	// 逐拍路径只读 alt_acc_q10，不重复做三角或除法。
	s->alt_acc_q10 = 0;
	{
		int sn, cs;

		ms_sincos_q15(FLIGHT_MAX_TILT_DEG100, &sn, &cs);
		if (cs > 0) {
			s32 tan_q15 = ms_round_div_s32(sn * MS_Q15_ONE, cs);
			s32 a_q16 = ms_mul_q15_s32(MODEL_GRAVITY_Q16, tan_q15);

			s->alt_acc_q10 = ms_round_div_s32(a_q16, 64);
		}
	}
}

void ManualSetpoint_Update(ManualSetpointState *s, u8 mode,
						   const int cmd[4], u8 rc_valid,
						   const euler_q_t *att, u8 att_valid,
						   s32 h_q16, s32 v_up_q16, u8 vert_valid,
						   ManualSetpointOutput *out)
{
	u8 center;
	s32 yaw_est;
	s32 yaw_rate;
	s32 s_roll, s_pitch;
	s32 vd_est;

	if (!out) return;
	ms_output_zero(out, mode);
	if (!s) return;

	// 模式切换：旧航向/锁高参考全部作废，下一有效拍从估计重建立。
	if (s->last_mode != mode) {
		s->last_mode = mode;
		s->yaw_ref_valid = 0;
		s->yaw_lock_valid = 0;
		s->alt_hold_valid = 0;
		s->z_ref_q16 = 0;
	}

	if (!rc_valid || !att_valid || !att || !att->ready) {
		// 失联、遥控无效或姿态无效：输出无效，旧参考失效。
		s->yaw_ref_valid = 0;
		s->yaw_lock_valid = 0;
		s->alt_hold_valid = 0;
		s->z_ref_q16 = 0;
		return;
	}

	yaw_est = Euler_GetYawDeg100(att);
	yaw_rate = (cmd[1] * FLIGHT_YAW_STICK_RATE_GAIN_Q10)
			   / MOTOR_STICK_MAX;

	if (!s->yaw_ref_valid) {
		// 新参考从当拍估计航向开始，不追赶旧航向。
		s->yaw_deg100 = yaw_est;
		s->yaw_ref_valid = 1;
		s->yaw_lock_valid = 0;
	}

	if (yaw_rate != 0) {
		// 打杆：解除固定航向，每拍使用当拍估计航向。
		s->yaw_lock_valid = 0;
		s->yaw_deg100 = yaw_est;
	} else if (!s->yaw_lock_valid) {
		// 回中首个有效姿态拍：锁存当拍估计航向，之后保持。
		s->yaw_deg100 = yaw_est;
		s->yaw_lock_valid = 1;
	}
	// 已锁定时 yaw_deg100 保持不变；外扰由后续航向外环纠回。

	out->valid = 1;
	out->attitude_valid = 1;
	out->yaw_lock_valid = s->yaw_lock_valid;
	out->yaw_deg100 = s->yaw_deg100;
	out->yaw_rate_d_q10 = yaw_rate;

	ms_limit_stick(cmd, &s_roll, &s_pitch);

	if (mode == FLIGHT_MODE_STABILIZED) {
		s32 q_yaw[4], q_tilt[4];

		ms_q_yaw(q_yaw, s->yaw_deg100);
		ms_tilt_quat(q_tilt, s_roll, s_pitch);
		ms_qmul(out->q_d, q_yaw, q_tilt);
		out->T_d_q16 = MotorMixer_ManualThrustQ16(cmd[0]);
		return;
	}

	// Altitude：水平加速度先从机体前/右转到 NED 北/东。
	{
		// 前向/右向加速度：Q10 系数 × Q15 杆量，输出 Q16。
		// 最大配置按 45° 估算：Q10 系数约 10042，乘 Q15 满杆约 3.29e8；
		// 旋转后的 a_N/a_E 最大约 6.4e5 Q16，仍远小于 s32。
		s32 a_f = ms_mul_q25_to_q16(s->alt_acc_q10, s_pitch);
		s32 a_r = ms_mul_q25_to_q16(s->alt_acc_q10, s_roll);
		int sy, cy;

		ms_sincos_full(s->yaw_deg100, &sy, &cy);
		out->a_n_d_q16 = ms_mul_q15_s32(a_f, cy)
						 - ms_mul_q15_s32(a_r, sy);
		out->a_e_d_q16 = ms_mul_q15_s32(a_f, sy)
						 + ms_mul_q15_s32(a_r, cy);
	}

	center = (cmd[0] >= -FLIGHT_ALT_STICK_DEADBAND
			  && cmd[0] <= FLIGHT_ALT_STICK_DEADBAND) ? 1u : 0u;
	vd_est = -v_up_q16;  // 输入向上为正，内部 NED 向下为正

	if (center) {
		// 回中先给零垂速制动；垂速足够小才锁存当拍高度。
		out->vz_d_q16 = 0;
		out->vz_valid = 1;
		if (!vert_valid) {
			s->alt_hold_valid = 0;
			s->z_ref_q16 = 0;
		} else if (s->alt_hold_valid) {
			out->z_ref_q16 = s->z_ref_q16;
			out->z_ref_valid = 1;
		} else if (vd_est <= MS_LOCK_VZ_Q16
				   && vd_est >= -MS_LOCK_VZ_Q16) {
			s->z_ref_q16 = -h_q16;
			s->alt_hold_valid = 1;
			out->z_ref_q16 = s->z_ref_q16;
			out->z_ref_valid = 1;
		}
	} else {
		s32 dead = FLIGHT_ALT_STICK_DEADBAND;
		s32 span = MOTOR_STICK_MAX - dead;

		// 再次离中清除旧锁高参考，改为杆量直接给定垂速。
		s->alt_hold_valid = 0;
		s->z_ref_q16 = 0;
		if (span <= 0) span = 1;
		if (cmd[0] > dead) {
			// 上升对应 NED 负垂速；(307-30)×32768≈9.1e6，fits s32。
			out->vz_d_q16 = -((cmd[0] - dead) * MS_VZ_UP_Q16)
							/ span;
			if (out->vz_d_q16 < -MS_VZ_UP_Q16) {
				out->vz_d_q16 = -MS_VZ_UP_Q16;
			}
		} else {
			out->vz_d_q16 = ((-cmd[0] - dead) * MS_VZ_DOWN_Q16)
							/ span;
			if (out->vz_d_q16 > MS_VZ_DOWN_Q16) {
				out->vz_d_q16 = MS_VZ_DOWN_Q16;
			}
		}
		out->vz_valid = 1;
	}
}
