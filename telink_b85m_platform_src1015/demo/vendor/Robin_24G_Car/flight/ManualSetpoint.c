/*
 * 手动给定模块：输入遥控杆量和估计状态，输出供后续控制器读取的给定。
 *
 * 机体系 FRD：X 向前、Y 向右、Z 向下；局部水平系 NED：N 向北、E 向东、D 向下。
 * 气压估计给出高度 h 和垂速 v_up，均向上为正，因此内部换算为
 * z = -h、v_D = -v_up，统一按 NED 向下为正参与高度控制。
 *
 * cmd[0..3] 依次是油门、偏航、俯仰、横滚；满行程 ±307、中位 0。
 * 右滚、前推、右偏航、上推油门为正。前推俯仰杆对应低头。
 * 横滚与俯仰会归一化成单位杆量，再按倾角上限生成倾斜；油门和偏航直接
 * 用杆量占满行程的比例映射到推力和偏航角速度，避免多一次定点取整。
 *
 * Stabilized：根据倾斜和航向构造期望四元数 q_d，油门分段线性给出总推力 T_d。
 * Altitude：输出 NED 水平加速度、垂速给定和可选的高度参考。
 * 两种模式都输出用于构造姿态的航向，以及绕 NED 向下轴的偏航角速度。
 * 打偏航杆时航向跟随当前估计值；回中后锁存当拍估计航向并保持。
 */
#include "ManualSetpoint.h"
#include "FlightConfig.h"
#include "FlightTuning.h"
#include "MotorMixer.h"
#include "ManualSetpointTuning.h"

#define MS_Q15_ONE       32768
#define MS_HALF_DEG100   9000
#define MS_S32_MIN       (-2147483647 - 1)
/* 对称舍入除法：结果四舍五入到最近整数，正负半值都向远离零的方向舍入。
 * 调用前须保证 |分子| + floor(分母/2) 仍在 s32 范围内，避免加舍入项时溢出；
 * 分母不大于 0 时直接返回 0。 */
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

/* 逐位求 floor(sqrt(x))，只返回整数部分。
 * 输入是两个归一化分量的整数平方和，输入上限为双满杆 2 × 32768² = 2^31，
 * 因此入参用 u32；开方结果与输入分量保持同一缩放，可直接当二维模长使用。 */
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

/* 两个归一化量相乘，结果保持同一缩放并对称舍入到最近值。
 * 两个分量绝对值都不超过 32768，平方最大 2^30，加舍入项后仍在 u32 内；
 * 计算全程用绝对值，最后再还原符号，避免负数右移实现差异。 */
static s32 ms_mul_q15(s32 a, s32 b)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 m = ms_abs_u32(a) * ms_abs_u32(b);
	s32 q = (s32)((m + 16384u) >> 15);

	return neg ? -q : q;
}

/*
 * 物理量（按 65536=1 的定点）乘归一化系数（32768=1），结果向零截断并
 * 保持物理量原来的缩放。把被乘数拆成高 16 位和低 16 位分别相乘再累加，
 * 避免完整乘积超出 32 位。这里用于按航向旋转水平加速度，以及初始化
 * g × tan(最大倾角)。
 * 45° 时定点三角函数近似得到的正切可能略大于 1，系数绝对值仍小于 33000；
 * 因此低位乘积小于 65536 × 33000，可用 u32 保存。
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
 * 满杆水平加速度系数 × 归一化杆量 → 水平加速度，结果对称舍入。
 * 30° 倾角时满杆约 5.66 m/s²，45° 上限约 9.8 m/s²。
 * 系数按 1024=1 m/s² 保存，杆量按 32768=1 保存；最大配置 45° 时系数
 * 约 10042、满杆 32768，乘积约 3.29e8，仍在 s32 内。若先把系数展开成
 * 65536=1 m/s²，约 6.4e5 乘满杆会超出 s32，所以保留这次中间缩放。
 */
static s32 ms_mul_q25_to_q16(s32 a_q10, s32 b_q15)
{
	s32 p = a_q10 * b_q15;

	return ms_round_div_s32(p, 512);  // 右移 9 位（除以 512），还原到输出的定点缩放
}

/* 四元数哈密顿积。把 a、b 写成标量 w 与向量 v，则
 *   (a ⊗ b).w = a.w × b.w - a.v · b.v
 *   (a ⊗ b).v = a.w × b.v + b.w × a.v + a.v × b.v。
 * 每个分量乘积先舍入还原到输入缩放，再参与加减，避免累加未缩放的乘积
 * 造成溢出或末位偏差。 */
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

/* 把以 0.01° 存储的角度换成定点弧度并求正弦。
 * 5857 / 1024 近似 2^15 × π / 18000；调用时角度已限在 0°..45°。
 * sin(r) ≈ r - r³/6 + r⁵/120；每次乘幂后都缩回原尺度，防止中间量越界。 */
static int ms_sin_poly(int ang)
{
	int r = (ang * 5857) >> 10;
	int r2 = (r * r) >> 15;
	int r3 = (r2 * r) >> 15;
	int r5 = (r3 * r2) >> 15;

	return r - r3 / 6 + r5 / 120;
}

/* 与正弦使用同一弧度换算，并用同一组乘幂项求余弦：
 * cos(r) ≈ 1 - r²/2 + r⁴/24 - r⁶/720，结果保留“1.0”的定点表示。 */
static int ms_cos_poly(int ang)
{
	int r = (ang * 5857) >> 10;
	int r2 = (r * r) >> 15;
	int r4 = (r2 * r2) >> 15;
	int r6 = (r4 * r2) >> 15;

	return MS_Q15_ONE - r2 / 2 + r4 / 24 - r6 / 720;
}

/* 输入范围为 ±90°，先用 sin(-x) = -sin(x)、cos(-x) = cos(x) 处理符号。
 * 超过 45° 时用 sin(x) = cos(90° - x)、cos(x) = sin(90° - x)，
 * 把送进多项式的角度限制在 0° 到 45°。 */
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

/* 航向 ψ 环绕到 [-180°, 180°]，再用半角构造绕 NED 向下轴的旋转。
 * q_yaw = [cos(ψ/2), 0, 0, sin(ψ/2)]，正航向由北朝东增加。 */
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
 * 把横滚/俯仰杆量限制到单位圆内。
 * 每轴先按满杆 ±307 线性归一化，再用共同分母限制二维模长：
 *   [s_roll, s_pitch] ← [s_roll, s_pitch] / max(1, sqrt(s_roll² + s_pitch²))。
 * 斜打双满杆时两轴各约 ±0.707，方向保持，合成模长约为 1；单轴满杆不变。
 * 输出右滚和前推为正。整数开方与舍入会引入末位误差。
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

	// 先把原始杆量限到满杆 ±307，再线性换算成归一化杆量：满杆 32768，
	// 中位 0。满杆值超出 s16，分量必须用 s32 保存。
	*s_roll = ms_round_div_s32(roll * MS_Q15_ONE, MOTOR_STICK_MAX);
	*s_pitch = ms_round_div_s32(pitch * MS_Q15_ONE, MOTOR_STICK_MAX);
	// 双满杆时每轴 32768，平方和正好 2^31，必须用 u32 承载，不能用 s32。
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
 * 将二维杆量变成绕水平轴的倾斜旋转（轴角表示）。令 s = [s_roll, -s_pitch, 0]，
 *   θ = α_max × ||s||，n = s / ||s||，
 *   q_tilt = [cos(θ/2), n_x × sin(θ/2), n_y × sin(θ/2), 0]。
 * 前推为正；绕 FRD 的 +Y 正转对应抬头，因此俯仰杆在旋转向量里取负号。
 * 杆量为零时直接输出单位四元数，避开归一化除零；模长超过 1 时先限到 1，
 * 保证倾斜角不超过 α_max。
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
	// 倾斜角 = 最大倾角 × 二维杆量模长，单位为 0.01°。
	// 模长最大 32768，最大配置 45° 时乘积约 1.47e8，仍在 s32 内。
	theta = (MS_TILT_DEG100 * (s32)mag) / MS_Q15_ONE;
	half = theta / 2;
	ms_sincos_q15(half, &sh, &ch);
	q[0] = ch;
	q[1] = ms_mul_q15(axis_x, sh);
	q[2] = ms_mul_q15(axis_y, sh);
	q[3] = 0;
}

/* 每拍先清空给定和有效标志。默认单位四元数只是占位，
 * 消费方按模式及有效标志读取本拍真正生成的量。 */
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
	s->alt_entry_wait = 0;
	s->alt_entry_protect = 0;
	s->yaw_deg100 = 0;
	s->z_ref_q16 = 0;
	// 高度不变时竖直推力抵消重力，水平与竖直分量之比为 tan(α_max)，
	// 所以满杆水平加速度上限为 g×tan(α_max)：30° 时约 5.66 m/s²，
	// 45° 时约 9.81 m/s²。该系数由构建工具从 FlightTuning.h 的唯一
	// 最大倾角派生，逐拍路径只读整数，不在板上调用三角函数。
	s->alt_acc_q10 = MS_ALT_ACC_Q10;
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
	s32 thr_cmd, yaw_cmd;

	if (!out) return;
	ms_output_zero(out, mode);
	if (!s) return;
	// 杆量限幅只做在输入端：油门/偏航先限到满杆 ±307；横滚/俯仰后面
	// 还要按二维单位圆共同缩放，避免斜打双满杆时倾斜角超过上限。
	thr_cmd = cmd[0];
	if (thr_cmd > MOTOR_STICK_MAX) thr_cmd = MOTOR_STICK_MAX;
	else if (thr_cmd < -MOTOR_STICK_MAX) thr_cmd = -MOTOR_STICK_MAX;
	yaw_cmd = cmd[1];
	if (yaw_cmd > MOTOR_STICK_MAX) yaw_cmd = MOTOR_STICK_MAX;
	else if (yaw_cmd < -MOTOR_STICK_MAX) yaw_cmd = -MOTOR_STICK_MAX;
	center = (thr_cmd >= -FLIGHT_ALT_STICK_DEADBAND
			  && thr_cmd <= FLIGHT_ALT_STICK_DEADBAND) ? 1u : 0u;

	// 模式切换：旧航向参考、锁存航向和锁高全部作废，下一有效拍从估计重建。
	// 切入 Altitude 时还要标记"等待首个有效垂向估计"，并根据切入瞬间油门
	// 是否离中设置入口保护，防止刚切入就被杆量垂速打断锁高。
	if (s->last_mode != mode) {
		s->last_mode = mode;
		s->yaw_ref_valid = 0;
		s->yaw_lock_valid = 0;
		s->alt_hold_valid = 0;
		s->z_ref_q16 = 0;
		s->alt_entry_wait = 0;
		s->alt_entry_protect = 0;
		if (mode == FLIGHT_MODE_ALTITUDE) {
			// K3 切入 Altitude 后等首个有效垂向估计立即锁高。
			s->alt_entry_wait = 1;
			// 切入时油门已离中：首次回中前优先保持切入锁高。
			s->alt_entry_protect = center ? 0u : 1u;
		}
	}

	if (!rc_valid || !att_valid || !att || !att->ready) {
		// 失联、遥控无效或姿态无效：输出 valid=0，作废旧航向、锁高和入口状态。
		// Altitude 下重新置“等待首个有效垂向估计”，恢复后按新一轮切入锁高，
		// 不复用失效前的参考；油门若仍离中，继续保持入口保护。
		s->yaw_ref_valid = 0;
		s->yaw_lock_valid = 0;
		s->alt_hold_valid = 0;
		s->z_ref_q16 = 0;
		s->alt_entry_wait = (mode == FLIGHT_MODE_ALTITUDE) ? 1u : 0u;
		s->alt_entry_protect = (mode == FLIGHT_MODE_ALTITUDE && !center)
							   ? 1u : 0u;
		return;
	}

	// ψ_d 是用于构造姿态给定的航向。打杆时每拍取当前估计航向 ψ_est，
	// 回中后保持锁存值。同时输出绕 NED 向下轴的偏航角速度给定
	// ν_d = ν_max × 偏航杆量 / 满杆量；ν_max 为满杆角速度，当前配置 3 rad/s。
	// 这里只给角速度、不积分航向，所以回中后不会追赶打杆期间少转的角度。
	yaw_est = Euler_GetYawDeg100(att);
	yaw_rate = (yaw_cmd * MS_YAW_RATE_Q10) / MOTOR_STICK_MAX;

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

		// 先定义相对航向的倾斜，再转到 NED，乘法顺序为 q_d = q_yaw ⊗ q_tilt。
		// 油门走分段线性总推力映射，低杆/中位/高杆分别对应 0、mg、T_max。
		ms_q_yaw(q_yaw, s->yaw_deg100);
		ms_tilt_quat(q_tilt, s_roll, s_pitch);
		ms_qmul(out->q_d, q_yaw, q_tilt);
		out->T_d_q16 = MotorMixer_ManualThrustQ16(thr_cmd);
		return;
	}

	/* Altitude 的 q_d、T_d 留待后续统一姿态/推力模块由加速度和航向解算，
	 * 这里只输出水平加速度。先在航向对齐的水平系中得到前向/右向给定
	 *   a_f = a_xy,max × s_pitch，a_r = a_xy,max × s_roll；
	 * 再用上面选定的航向 ψ_d 转到 NED：
	 *   a_N = a_f × cos(ψ_d) - a_r × sin(ψ_d)
	 *   a_E = a_f × sin(ψ_d) + a_r × cos(ψ_d)。
	 * 例如 ψ_d = 90°（机头朝东）时，前推主要产生东向加速度。
	 * 两项都是遥控前馈。最大 45° 配置下满杆加速度约 9.8 m/s²，
	 * 加速度系数与归一化杆量的乘积约 3.3e8，仍在 s32 内。
	 */
	{
		s32 a_f = ms_mul_q25_to_q16(s->alt_acc_q10, s_pitch);
		s32 a_r = ms_mul_q25_to_q16(s->alt_acc_q10, s_roll);
		int sy, cy;

		ms_sincos_full(s->yaw_deg100, &sy, &cy);
		out->a_n_d_q16 = ms_mul_q15_s32(a_f, cy)
						 - ms_mul_q15_s32(a_r, sy);
		out->a_e_d_q16 = ms_mul_q15_s32(a_f, sy)
						 + ms_mul_q15_s32(a_r, cy);
	}

	/* Altitude 垂向给定按锁高状态分四种情况：
	 *   1) K3 切入后的首个有效垂向估计拍立即锁存 z_ref=-h，不等待升降速度归零；
	 *   2) 离中切入时，首次回中前保持入口保护，只维持切入时的锁高；
	 *   3) 正常杆量控垂速后回中，当拍立即锁存当拍有效高度；
	 *   4) 正常离中才清除锁高，改由油门杆给出目标垂速 v_D,d。
	 * 锁高时 v_D,d=0 是前馈，后续高度环用 z_ref-z 生成目标垂速。
	 */
	if (s->alt_entry_wait) {
		// 等待锁高期间目标垂速先给 0，相当于要求保持当前高度；
		// 高度参考一旦有效，高度环会自行生成修正量。
		out->vz_d_q16 = 0;
		out->vz_valid = 1;
		if (vert_valid) {
			// 首个有效高度：立即锁存，正在上升还是下降都不等待。
			// 高度为最小有符号值时不能取反，本拍保持等待，下一拍重试。
			if (h_q16 == MS_S32_MIN) {
				s->alt_hold_valid = 0;
				s->z_ref_q16 = 0;
			} else {
				s->z_ref_q16 = -h_q16;
				s->alt_hold_valid = 1;
				s->alt_entry_wait = 0;
				out->z_ref_q16 = s->z_ref_q16;
				out->z_ref_valid = 1;
			}
		}
		if (center) {
			// 第一次回中只解除入口保护，高度参考不变。
			s->alt_entry_protect = 0;
		}
		return;
	}

	if (s->alt_entry_protect) {
		// 离中切入后优先保持高度；首次回中前不进入杆量控垂速，
		// 避免刚切入 Altitude 就被仍离中的油门杆拉走。
		if (!vert_valid) {
			// 垂向估计失效：旧锁高作废，回到等待状态，恢复后重新锁存。
			s->alt_hold_valid = 0;
			s->z_ref_q16 = 0;
			s->alt_entry_wait = 1;
		}
		out->vz_d_q16 = 0;
		out->vz_valid = 1;
		if (s->alt_hold_valid) {
			out->z_ref_q16 = s->z_ref_q16;
			out->z_ref_valid = 1;
		}
		if (center) s->alt_entry_protect = 0;
		return;
	}

	if (center) {
		// 正常回中：若此前离中已清除参考，当拍有效高度立即锁存；
		// 若已有参考（例如 K3 切入后尚未离中），保持原锁存高度，
		// 避免回中动作把高度参考改成当前高度。
		out->vz_d_q16 = 0;
		out->vz_valid = 1;
		if (!vert_valid) {
			s->alt_hold_valid = 0;
			s->z_ref_q16 = 0;
		} else if (!s->alt_hold_valid) {
			// 最小有符号高度不能取反；保持无锁高，恢复可表示高度后重锁。
			if (h_q16 == MS_S32_MIN) {
				s->z_ref_q16 = 0;
				s->alt_hold_valid = 0;
			} else {
				s->z_ref_q16 = -h_q16;
				s->alt_hold_valid = 1;
			}
		}
		if (s->alt_hold_valid) {
			out->z_ref_q16 = s->z_ref_q16;
			out->z_ref_valid = 1;
		}
	} else {
		s32 dead = FLIGHT_ALT_STICK_DEADBAND;
		s32 span = MOTOR_STICK_MAX - dead;

		// 离中立即清除锁高。令 u = 油门杆量，d = 死区（30），S = 满杆量（307）。
		// u > d 时，v_D,d = -v_up,max × (u - d) / (S - d)；
		// u < -d 时，v_D,d = v_down,max × (-u - d) / (S - d)。
		// 两侧都从死区边缘的 0 连续增大。NED 下 v_D 正为下降：
		// 上推油门得到负值（上升），下拉得到正值（下降），与摇杆方向一致。
		s->alt_hold_valid = 0;
		s->z_ref_q16 = 0;
		if (span <= 0) span = 1;
		if (thr_cmd > dead) {
			// 杆量已限 ±307；满杆速度只作为映射系数，输出不再夹目标垂速。
			out->vz_d_q16 = -((thr_cmd - dead) * MS_ALT_VZ_UP_Q16)
							/ span;
		} else {
			out->vz_d_q16 = ((-thr_cmd - dead) * MS_ALT_VZ_DOWN_Q16)
							/ span;
		}
		out->vz_valid = 1;
	}
}
