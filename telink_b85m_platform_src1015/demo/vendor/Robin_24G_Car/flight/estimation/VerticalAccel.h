#ifndef VERTICAL_ACCEL_H
#define VERTICAL_ACCEL_H

#include <types.h>
#include "UserEuler.h"

// 机体 FRD 加速度和同一拍 Q15 四元数；NED 向下为正。
typedef struct __attribute__((aligned(4))) {
	s32 az_mm_s2;
	u32 imu_tick;
	u32 imu_sequence;
	u32 last_tick;
	u8 valid;
} VerticalAccel;

void VerticalAccel_Init(VerticalAccel *a);
// q 来自同一拍 AttitudeEstimate；att_ready/imu_valid 必须同时为 1。
u8 VerticalAccel_Update(VerticalAccel *a, const euler_q_t *q,
						const s32 acc_mg[3], u32 imu_tick,
						u32 imu_sequence, u8 att_ready, u8 imu_valid);

/* 参考姿态诊断只保留 q[4]，避免复制整个 euler_q_t 占用 RAM。 */
u8 VerticalAccel_UpdateQ(VerticalAccel *a, const s32 q[4],
						 const s32 acc_mg[3], u32 imu_tick,
						 u32 imu_sequence, u8 att_ready, u8 imu_valid);

#endif
