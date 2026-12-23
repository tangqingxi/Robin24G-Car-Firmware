#ifndef ATTITUDE_THRUST_SETPOINT_H
#define ATTITUDE_THRUST_SETPOINT_H

#include <types.h>
#include "ManualSetpoint.h"
#include "Altitude_mc_pos_control.h"

// 横滚、俯仰、航向每计数为 π/18000 rad，推力 65536 表示 1 N。
typedef struct __attribute__((aligned(4))) {
	s32 angle_deg100[3];
	s32 T_d_q16;
	s32 yaw_rate_ff_q10; // 1024 表示 1 rad/s
	u8 valid;
} AttitudeThrustSetpointOutput;

void AttitudeThrustSetpoint_Update(u8 mode, const ManualSetpointOutput *msp,
	const AltitudeMcPosControlOutput *alt, const euler_q_t *att,
	AttitudeThrustSetpointOutput *out);
#endif
