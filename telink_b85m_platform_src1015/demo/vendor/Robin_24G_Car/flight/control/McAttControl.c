#include "McAttControl.h"
#include "FlightConfig.h"
#include "McControlTuning.h"

#define ATT_ONE       32768
#define ATT_S32_MAX   2147483647
#define ATT_S32_MIN   (-2147483647 - 1)

static const s32 s_att_kp_q16[3] = {
	MC_ATT_KP_ROLL_Q16, MC_ATT_KP_PITCH_Q16, MC_ATT_KP_YAW_Q16
};

static u32 att_abs_u32(s32 v)
{
	return (v < 0) ? ((u32)(-(v + 1)) + 1u) : (u32)v;
}

static u8 att_add_checked(s32 a, s32 b, s32 *out)
{
	if (b > 0 && a > ATT_S32_MAX - b) return 0;
	if (b < 0 && a < ATT_S32_MIN - b) return 0;
	*out = a + b;
	return 1;
}

/* 16 位分段计算 32×32 无符号乘积。 */
static void att_prod_u32(u32 a, u32 b, u32 *lo, u32 *hi)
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

/* 计算 a×b/2^shift。先对绝对值取整，恰好半格时远离零。
 * 角度和增益相乘后右移 22 位，结果均为 Q10，1024 表示 1 rad/s。
 * 使用高低两个字保留完整乘积，避免负数右移和有符号溢出。
 */
static u8 att_mul_shift_round(s32 a, s32 b, u32 shift, s32 *out)
{
	u32 lo, hi, q;
	u8 neg = (a < 0) != (b < 0);
	if (!shift || shift >= 32u) return 0;
	if (!a || !b) { *out = 0; return 1; }
	att_prod_u32(att_abs_u32(a), att_abs_u32(b), &lo, &hi);
	if (hi >> shift) return 0;
	q = (hi << (32u - shift)) | (lo >> shift);
	if (lo & (1u << (shift - 1u))) {
		if (q == 0xffffffffu) return 0;
		++q;
	}
	if (q > (neg ? 0x80000000u : 0x7fffffffu)) return 0;
	*out = q == 0x80000000u ? ATT_S32_MIN : (neg ? -(s32)q : (s32)q);
	return 1;
}

static void att_zero(McAttControlOutput *out)
{
	out->omega_d_q10[0] = 0;
	out->omega_d_q10[1] = 0;
	out->omega_d_q10[2] = 0;
	out->valid = 0;
}

void McAttControl_Update(const s32 angle_deg100[3], u8 valid,
	const AttitudeThrustSetpointOutput *sp, McAttControlOutput *out)
{
	int i;
	s32 rate[3];
	if (!out) return;
	att_zero(out);
	if (!valid || !angle_deg100 || !sp || !sp->valid) return;
	for (i = 0; i < 3; i++) {
		s32 e, rad_q16;
		if (angle_deg100[i] < -18000 || angle_deg100[i] > 18000 ||
			sp->angle_deg100[i] < -18000 || sp->angle_deg100[i] > 18000) return;
		e = sp->angle_deg100[i] - angle_deg100[i];
		if (e > 18000) e -= 36000;
		if (e < -18000) e += 36000;
		// 偏航打杆时只用角速度前馈，避免慢拍航向与当前航向相互抵消。
		if (i == 2 && sp->yaw_rate_ff_q10) e = 0;
		// 11713 / 1024 近似 π×65536/18000，误差转为 65536 表示 1 rad。
		rad_q16 = (e * 11713 + (e < 0 ? -512 : 512)) / 1024;
		if (!att_mul_shift_round(rad_q16, s_att_kp_q16[i], 22, &rate[i])) return;
	}
	if (!att_add_checked(rate[2], sp->yaw_rate_ff_q10, &rate[2])) return;
	for (i = 0; i < 3; i++) out->omega_d_q10[i] = rate[i];
	out->valid = 1;
}
