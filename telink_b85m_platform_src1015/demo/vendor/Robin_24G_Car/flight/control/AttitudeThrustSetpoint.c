#include "AttitudeThrustSetpoint.h"
#include "model.h"
#include "FastDivide.h"

static void ats_prod_u32(u32 a, u32 b, u32 *lo, u32 *hi)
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

void AttitudeThrustSetpoint_Update(u8 mode, const ManualSetpointOutput *msp,
	const AltitudeMcPosControlOutput *alt, const euler_q_t *att,
	AttitudeThrustSetpointOutput *out)
{
	s32 thrust;
	if (!out) return;
	out->valid = 0;
	out->T_d_q16 = 0;
	if (!msp || !msp->valid || !msp->attitude_valid || msp->mode != mode) return;
	if (mode == FLIGHT_MODE_STABILIZED) {
		thrust = msp->T_d_q16;
	} else if (mode == FLIGHT_MODE_ALTITUDE) {
		u32 lo, hi, q, top, rem, xy;
		s32 x, y, proj;
		if (!alt || !alt->valid || !att || !att->ready || MODEL_MASS_MG <= 0) return;
		// 竖直推力为质量乘以重力加速度与向下加速度之差。
		// 质量每计数为 10^-6 kg，加速度 65536 表示 1 m/s²。
		if (alt->a_altz_d_q16 >= MODEL_GRAVITY_Q16) return;
		ats_prod_u32((u32)MODEL_GRAVITY_Q16 - (u32)alt->a_altz_d_q16,
					 MODEL_MASS_MG, &lo, &hi);
		fast_div_words(lo, hi, 1000000u, &q, &top, &rem);
		if (top || q >= 0x7fffffffu) return;
		if (rem >= 500000u) q++;
		// 四元数分量 32768 表示 1。由实际姿态计算竖直投影，补偿最多两倍。
		x = att->q[1];
		y = att->q[2];
		if (x < -32768 || x > 32768 || y < -32768 || y > 32768) return;
		xy = (u32)(x*x) + (u32)(y*y);
		proj = 32768 - (s32)(xy >> 14);
		if (proj < 16384) proj = 16384;
		fast_div_words(q << 15, q >> 17, (u32)proj, &lo, &hi, &rem);
		if (hi || lo >= 0x7fffffffu) return;
		thrust = (s32)(lo + (2u * rem >= (u32)proj));
	} else return;
	if (thrust < 0) return;
	out->angle_deg100[0] = msp->roll_deg100;
	out->angle_deg100[1] = msp->pitch_deg100;
	out->angle_deg100[2] = msp->yaw_deg100;
	out->yaw_rate_ff_q10 = msp->yaw_rate_d_q10;
	out->T_d_q16 = thrust;
	out->valid = 1;
}
