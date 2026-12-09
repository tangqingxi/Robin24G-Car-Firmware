/*
 * AttitudeControl.c
 *
 * 四元数姿态外环 + 偏航前馈。
 *
 *   q_des = q_yaw ⊗ q_pitch ⊗ q_roll
 *   q_err = inverse(q_est) ⊗ q_des
 *   目标角速度 = 2 × q_err 向量部 × 各轴独立 P + 偏航前馈
 *
 * 坐标与单位：
 *   - 遥控杆量 cmd[4]：thr, yaw, pitch, roll，约 ±307；
 *   - 目标横滚/俯仰 tgt_att：0.01°，右滚/抬头为正；
 *   - q_yaw 是期望相对航向，q_des/q_err 为 Q15；
 *   - 输出 tgt_rate[3]：Q10 rad/s，机体系 roll/pitch/yaw；
 *   - 偏航杆给世界竖直轴角速度，投影到机体系后作为前馈。
 *
 * 偏航积分只在已解锁、姿态有效且总推力 >0 时按实际 dt 进行；
 * 上锁/零推力只保持当前期望航向，重新建立参考时从当前估计偏航初始化。
 * 定点运算全部使用有界 32 位整数；三角函数先做象限归约再多项式。
 */
#include "AttitudeControl.h"
#include "FlightConfig.h"
#include "FlightTuning.h"

#define ATT_ONE          32768
#define ATT_HALF_DEG100  9000   // 90.00°
// 偏航积分定点：1 LSB 对应 1/2^20 个 0.01°；dt 与角速度做溢出保护，
// 正常 5 ms 控制拍和默认 3 rad/s 满杆远低于这两个上限。
#define ATT_YAW_UNIT              (1 << 20)
#define ATT_YAW_MAX_DT_100US      750
#define ATT_YAW_RATE_LIMIT_Q10    4096

static int att_clamp(int v, int lim)
{
	if (v > lim) return lim;
	if (v < -lim) return -lim;
	return v;
}

static u32 att_abs_u32(s32 v)
{
	return (v < 0) ? ((u32)(-(v + 1)) + 1u) : (u32)v;
}

/* Q15 对称舍入乘法：|a|、|b|≤32768，乘积在 u32 内。 */
static s32 att_mul_q15(s32 a, s32 b)
{
	u8 neg = ((a < 0) != (b < 0)) ? 1u : 0u;
	u32 m = att_abs_u32(a) * att_abs_u32(b);
	s32 q = (s32)((m + 16384u) >> 15);

	return neg ? -q : q;
}

/* Q15 四元数乘法；四项和远小于 s32。 */
static void att_qmul(s32 out[4], const s32 a[4], const s32 b[4])
{
	s32 w = att_mul_q15(a[0], b[0]) - att_mul_q15(a[1], b[1])
			- att_mul_q15(a[2], b[2]) - att_mul_q15(a[3], b[3]);
	s32 x = att_mul_q15(a[0], b[1]) + att_mul_q15(a[1], b[0])
			+ att_mul_q15(a[2], b[3]) - att_mul_q15(a[3], b[2]);
	s32 y = att_mul_q15(a[0], b[2]) - att_mul_q15(a[1], b[3])
			+ att_mul_q15(a[2], b[0]) + att_mul_q15(a[3], b[1]);
	s32 z = att_mul_q15(a[0], b[3]) + att_mul_q15(a[1], b[2])
			- att_mul_q15(a[2], b[1]) + att_mul_q15(a[3], b[0]);

	out[0] = w;
	out[1] = x;
	out[2] = y;
	out[3] = z;
}

static u32 att_isqrt(u32 x)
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

/* 四元数归一化：先按 Q14 求模，避免 Q15 平方和刚好碰到 u32 上限。 */
static void att_qnorm(s32 q[4])
{
	u32 n2 = 0;
	u32 n;
	u8 i;

	for (i = 0; i < 4; i++) {
		s32 v = q[i] >> 1;
		u32 a = att_abs_u32(v);

		n2 += a * a;
	}
	n = att_isqrt(n2);
	if (!n) {
		q[0] = ATT_ONE; q[1] = 0; q[2] = 0; q[3] = 0;
		return;
	}
	for (i = 0; i < 4; i++) {
		s32 num = q[i] * ATT_ONE;
		s32 den = (s32)(2u * n);
		s32 out;

		if (num >= 0) out = (num + den / 2) / den;
		else out = -(((-num) + den / 2) / den);
		q[i] = out;
	}
}

/* 0.01° 正弦多项式，输入 |ang|≤4500（45°）。 */
static int att_sin_poly(int ang)
{
	int r = (ang * 5857) >> 10;
	int r2 = (r * r) >> 15;
	int r3 = (r2 * r) >> 15;
	int r5 = (r3 * r2) >> 15;

	return r - r3 / 6 + r5 / 120;
}

static int att_cos_poly(int ang)
{
	int r = (ang * 5857) >> 10;
	int r2 = (r * r) >> 15;
	int r4 = (r2 * r2) >> 15;
	int r6 = (r4 * r2) >> 15;

	return ATT_ONE - r2 / 2 + r4 / 24 - r6 / 720;
}

/* 0.01° 全象限 sin/cos，输入限制在 ±9000（±90°）。
 * 大于 45° 时用 sin(90-x)=cos(x)、cos(90-x)=sin(x) 归约。 */
static void att_sincos_q15(int ang, int *s, int *c)
{
	int sign = 1;
	int ax = ang;
	int sn, cs;

	if (ax < 0) {
		sign = -1;
		ax = -ax;
	}
	if (ax > ATT_HALF_DEG100) ax = ATT_HALF_DEG100;
	if (ax <= 4500) {
		sn = att_sin_poly(ax);
		cs = att_cos_poly(ax);
	} else {
		int y = ATT_HALF_DEG100 - ax;

		sn = att_cos_poly(y);
		cs = att_sin_poly(y);
	}
	*s = sign * sn;
	*c = cs;
}

/* 由 0.01° 偏航角构造 q_z；输入先按 ±18000 环绕。 */
static void att_qz(s32 q[4], int yaw_deg100)
{
	int s, c;

	while (yaw_deg100 > 18000) yaw_deg100 -= 36000;
	while (yaw_deg100 < -18000) yaw_deg100 += 36000;
	att_sincos_q15(yaw_deg100 / 2, &s, &c);
	q[0] = c;
	q[1] = 0;
	q[2] = 0;
	q[3] = s;
}

void AttitudeControl_Init(AttitudeControl *ac)
{
	int i;

	ac->tgt_att[0] = 0;
	ac->tgt_att[1] = 0;
	ac->tgt_yaw_rate = 0;
	ac->stick_last[0] = 0;
	ac->stick_last[1] = 0;
	ac->stick_yaw_last = 0;
	ac->yaw_deg100 = 0;
	ac->yaw_half_rem = 0;
	ac->yaw_deg_rem = 0;
	ac->valid = 0;
	ac->yaw_ref_valid = 0;
	for (i = 0; i < 4; i++) {
		ac->q_yaw[i] = (i == 0) ? ATT_ONE : 0;
		ac->q_des[i] = ac->q_yaw[i];
		ac->q_err[i] = ac->q_yaw[i];
	}
	for (i = 0; i < 3; i++) ac->tgt_rate[i] = 0;
}

void AttitudeControl_OnStick(AttitudeControl *ac, const int cmd[4])
{
	int roll_cmd = cmd[3];
	int pitch_cmd = cmd[2];
	int yaw_cmd = cmd[1];
	u8 att_changed = !ac->valid
		|| roll_cmd != ac->stick_last[0]
		|| pitch_cmd != ac->stick_last[1];
	u8 yaw_changed = !ac->valid
		|| yaw_cmd != ac->stick_yaw_last;

	if (!att_changed && !yaw_changed) return;

	if (att_changed) {
		ac->tgt_att[0] = att_clamp(
			(roll_cmd * FLIGHT_MAX_TILT_DEG100) / FLIGHT_STICK_MAX,
			FLIGHT_MAX_TILT_DEG100);
		ac->tgt_att[1] = att_clamp(
			-(pitch_cmd * FLIGHT_MAX_TILT_DEG100) / FLIGHT_STICK_MAX,
			FLIGHT_MAX_TILT_DEG100);
		ac->stick_last[0] = roll_cmd;
		ac->stick_last[1] = pitch_cmd;
	}
	if (yaw_changed) {
		ac->tgt_yaw_rate = (yaw_cmd * FLIGHT_YAW_STICK_RATE_GAIN_Q10)
						   / FLIGHT_STICK_MAX;
		ac->stick_yaw_last = yaw_cmd;
	}
	ac->valid = 1;
}

void AttitudeControl_Update(AttitudeControl *ac, const euler_q_t *att,
							u8 armed, s32 total_thrust_q16, u32 dt_ticks)
{
	s32 qe[4];
	s32 qr[4], qp[4];
	s32 tmp[4];
	int s, c;
	int ff_x, ff_y, ff_z;
	int i;

	if (!att || !att->ready || !armed) {
		ac->yaw_ref_valid = 0;
		for (i = 0; i < 3; i++) ac->tgt_rate[i] = 0;
		return;
	}
	qe[0] = att->q[0];
	qe[1] = att->q[1];
	qe[2] = att->q[2];
	qe[3] = att->q[3];

	// 重新建立参考：从当前估计偏航初始化，不追赶停机前旧航向。
	if (!ac->yaw_ref_valid) {
		int r, p, y;

		Euler_GetEulerDeg100(att, &r, &p, &y);
		ac->yaw_deg100 = y;
		// 新参考从当前估计航向开始，同时清掉旧参考的积分余数。
		ac->yaw_half_rem = 0;
		ac->yaw_deg_rem = 0;
		att_qz(ac->q_yaw, y);
		ac->yaw_ref_valid = 1;
	}

	// 已解锁且总推力 >0 时按实际 dt 积分期望偏航；零推力暂停。
	if (total_thrust_q16 > 0 && dt_ticks > 0) {
		s32 dt_100us = (s32)((dt_ticks + FLIGHT_TICKS_PER_100US / 2)
							 / FLIGHT_TICKS_PER_100US);
		s32 rate = ac->tgt_yaw_rate;
		s32 prod;
		s32 acc;
		s32 half;
		s32 acc_deg;
		s32 ddeg;
		s32 dq[4];

		// 溢出保护：正常 5 ms 拍、默认 3 rad/s 满杆远低于上限。
		if (dt_100us > ATT_YAW_MAX_DT_100US) {
			dt_100us = ATT_YAW_MAX_DT_100US;
		}
		if (rate > ATT_YAW_RATE_LIMIT_Q10) rate = ATT_YAW_RATE_LIMIT_Q10;
		else if (rate < -ATT_YAW_RATE_LIMIT_Q10) rate = -ATT_YAW_RATE_LIMIT_Q10;
		prod = rate * dt_100us * 293;
		// 半角增量保留跨拍余数；有符号除法向零截断，±小杆量严格对称。
		acc = ac->yaw_half_rem + prod;
		half = acc / ATT_YAW_UNIT;
		ac->yaw_half_rem = acc - half * ATT_YAW_UNIT;
		// 标量航向用整角余数同步累积，避免长期只累加 2×half 造成漂移。
		acc_deg = ac->yaw_deg_rem + 2 * prod;
		ddeg = acc_deg / ATT_YAW_UNIT;
		ac->yaw_deg_rem = acc_deg - ddeg * ATT_YAW_UNIT;

		if (half > ATT_HALF_DEG100) half = ATT_HALF_DEG100;
		else if (half < -ATT_HALF_DEG100) half = -ATT_HALF_DEG100;
		att_sincos_q15((int)half, &s, &c);
		dq[0] = c; dq[1] = 0; dq[2] = 0; dq[3] = s;
		att_qmul(tmp, dq, ac->q_yaw);
		for (i = 0; i < 4; i++) ac->q_yaw[i] = tmp[i];
		att_qnorm(ac->q_yaw);
		ac->yaw_deg100 += ddeg;
		while (ac->yaw_deg100 > 18000) ac->yaw_deg100 -= 36000;
		while (ac->yaw_deg100 < -18000) ac->yaw_deg100 += 36000;
	}

	// q_des = q_yaw ⊗ q_pitch ⊗ q_roll。
	att_sincos_q15(ac->tgt_att[0] / 2, &s, &c);
	qr[0] = c; qr[1] = s; qr[2] = 0; qr[3] = 0;
	att_sincos_q15(ac->tgt_att[1] / 2, &s, &c);
	qp[0] = c; qp[1] = 0; qp[2] = s; qp[3] = 0;
	att_qmul(tmp, ac->q_yaw, qp);
	att_qmul(ac->q_des, tmp, qr);

	// q_err = inverse(q_est) ⊗ q_des；短路径符号统一。
	tmp[0] = qe[0]; tmp[1] = -qe[1]; tmp[2] = -qe[2]; tmp[3] = -qe[3];
	att_qmul(ac->q_err, tmp, ac->q_des);
	if (ac->q_err[0] < 0) {
		for (i = 0; i < 4; i++) ac->q_err[i] = -ac->q_err[i];
	}

	// 世界竖直轴（FRD 向下 +Z）在机体系的投影。
	{
		int vx = ((qe[1] * qe[3]) >> 14) - ((qe[0] * qe[2]) >> 14);
		int vy = ((qe[0] * qe[1]) >> 14) + ((qe[2] * qe[3]) >> 14);
		int vz = ATT_ONE - ((qe[1] * qe[1]) >> 14)
				 - ((qe[2] * qe[2]) >> 14);

		ff_x = (ac->tgt_yaw_rate * vx) >> 15;
		ff_y = (ac->tgt_yaw_rate * vy) >> 15;
		ff_z = (ac->tgt_yaw_rate * vz) >> 15;
	}

	// 2×误差四元数向量部 × 各轴独立增益 + 偏航前馈。
	ac->tgt_rate[0] = ((2 * ac->q_err[1]) * FLIGHT_ATT_KP_ROLL_Q8)
					  >> 13;
	ac->tgt_rate[1] = ((2 * ac->q_err[2]) * FLIGHT_ATT_KP_PITCH_Q8)
					  >> 13;
	ac->tgt_rate[2] = ((2 * ac->q_err[3]) * FLIGHT_ATT_KP_YAW_Q8)
					  >> 13;
	ac->tgt_rate[0] += ff_x;
	ac->tgt_rate[1] += ff_y;
	ac->tgt_rate[2] += ff_z;
}

void AttitudeControl_ClearOutputs(AttitudeControl *ac)
{
	int i;

	for (i = 0; i < 3; i++) ac->tgt_rate[i] = 0;
}

void AttitudeControl_Inhibit(AttitudeControl *ac)
{
	int i;

	ac->tgt_att[0] = 0;
	ac->tgt_att[1] = 0;
	ac->tgt_yaw_rate = 0;
	ac->yaw_deg100 = 0;
	ac->yaw_half_rem = 0;
	ac->yaw_deg_rem = 0;
	ac->valid = 0;
	ac->yaw_ref_valid = 0;
	for (i = 0; i < 4; i++) {
		ac->q_yaw[i] = (i == 0) ? ATT_ONE : 0;
		ac->q_des[i] = ac->q_yaw[i];
		ac->q_err[i] = ac->q_yaw[i];
	}
	AttitudeControl_ClearOutputs(ac);
}
