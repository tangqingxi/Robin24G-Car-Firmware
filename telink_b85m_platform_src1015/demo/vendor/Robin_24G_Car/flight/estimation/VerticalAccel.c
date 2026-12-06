#include "VerticalAccel.h"

// Q15 四元数旋转矩阵第 3 行（机体 FRD -> NED 的 Z 行）。
// r20 = 2(q1q3 - q0q2)
// r21 = 2(q2q3 + q0q1)
// r22 = 1 - 2(q1^2 + q2^2)
// 先分别右移 15 位，避免 Q15 乘积在中间值溢出。
static s32 matrix_row_z(const s32 q[4], s32 *r20, s32 *r21, s32 *r22)
{
	s32 q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];

	*r20 = 2 * ((q1 * q3) >> 15) - 2 * ((q0 * q2) >> 15);
	*r21 = 2 * ((q2 * q3) >> 15) + 2 * ((q0 * q1) >> 15);
	*r22 = 32768 - 2 * (((q1 * q1) >> 15) + ((q2 * q2) >> 15));
	return 0;
}

void VerticalAccel_Init(VerticalAccel *a)
{
	a->az_mm_s2 = 0;
	a->imu_tick = 0;
	a->imu_sequence = 0;
	a->last_tick = 0;
	a->valid = 0;
}

u8 VerticalAccel_UpdateQ(VerticalAccel *a, const s32 q[4],
						 const s32 acc_mg[3], u32 imu_tick,
						 u32 imu_sequence, u8 att_ready, u8 imu_valid)
{
	s32 r20, r21, r22;
	s32 proj_q15;
	s32 proj_mg;
	s32 az_mg;
	s32 num;

	a->valid = 0;
	a->imu_tick = imu_tick;
	a->imu_sequence = imu_sequence;
	if (!att_ready || !imu_valid || imu_tick == a->last_tick) {
		return 0;
	}
	a->last_tick = imu_tick;

	matrix_row_z(q, &r20, &r21, &r22);
	// Q15 矩阵行乘 mg 加速度，右移回 mg；三个乘积约 1.6e9，仍在 s32 范围。
	proj_q15 = r20 * acc_mg[0] + r21 * acc_mg[1] + r22 * acc_mg[2];
	proj_mg = proj_q15 >> 15;
	// 加速度计静止时 z 轴约为 -1000 mg；NED 向下为正，补回重力。
	az_mg = proj_mg + 1000;
	// 1 mg = 9.80665 mm/s²；用 9807/1000 做最近整数舍入。
	num = az_mg * 9807;
	a->az_mm_s2 = (num >= 0) ? (num + 500) / 1000 : (num - 500) / 1000;
	a->valid = 1;
	return 1;
}

u8 VerticalAccel_Update(VerticalAccel *a, const euler_q_t *q,
						const s32 acc_mg[3], u32 imu_tick,
						u32 imu_sequence, u8 att_ready, u8 imu_valid)
{
	return VerticalAccel_UpdateQ(a, q->q, acc_mg, imu_tick,
								 imu_sequence, att_ready, imu_valid);
}
