#ifndef MC_ATT_CONTROL_H
#define MC_ATT_CONTROL_H

#include <types.h>
#include "AttitudeThrustSetpoint.h"

typedef struct __attribute__((aligned(4))) {
	s32 omega_d_q10[3];   // 机体三轴期望角速度，单位 rad/s
	u8 valid;
} McAttControlOutput;

// 角度每计数为 π/18000 rad，机体系角速度 1024 表示 1 rad/s。
void McAttControl_Update(const s32 angle_deg100[3], u8 valid,
	const AttitudeThrustSetpointOutput *sp, McAttControlOutput *out);
#endif
