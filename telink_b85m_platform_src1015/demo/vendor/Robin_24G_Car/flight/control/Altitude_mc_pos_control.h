#ifndef ALTITUDE_MC_POS_CONTROL_H
#define ALTITUDE_MC_POS_CONTROL_H

#include <types.h>
#include "ManualSetpoint.h"

/*
 * Altitude 垂向 P–PID 控制器。
 *
 * 坐标：NED，向下为正。
 *   z      = -h      Q16 m
 *   v_D    = -v_up   Q16 m/s
 *   a_altz Q16 m/s²
 *
 * 输入：
 *   setpoint->z_ref_q16 / z_ref_valid   锁高参考，NED Q16 m
 *   setpoint->vz_d_q16 / vz_valid       离中垂速给定，NED Q16 m/s
 *   h_q16 / v_up_q16                    同拍气压估计，向上为正
 *   vert_valid                          同拍估计有效
 *   dt_ticks                            本拍实际控制间隔，系统 tick
 *
 * 输出：
 *   a_altz_d_q16  Q16 m/s²，NED 向下为正
 *   valid         1 表示本拍控制量和估计均有效
 *
 * 本模块输出目标垂速和垂向加速度给定，不解算姿态和总推力，不驱动电机。
 */

typedef struct __attribute__((aligned(4))) {
	s32 a_altz_d_q16;       // Q16 m/s²，NED 向下为正
	s32 vz_d_q16;           // 高度环或离中杆量给出的目标垂速，Q16 m/s，NED
	u8 valid;               // 1=本拍输出有效
} AltitudeMcPosControlOutput;

typedef struct __attribute__((aligned(4))) {
	s32 i_q16;              // 垂速积分状态，Q16 m/s²
	s32 v_prev_q16;         // 上一拍实测 NED 垂速，Q16 m/s
	u8 have_prev;           // 1=已有微分历史
} AltitudeMcPosControlState;

void AltitudeMcPosControl_Init(AltitudeMcPosControlState *s);

/*
 * 每个 200 Hz 控制拍调用一次。
 * altitude_mode=0 或输入/估计失效时清除积分和微分历史，并输出 valid=0。
 */
void AltitudeMcPosControl_Update(AltitudeMcPosControlState *s,
								 u8 altitude_mode,
								 const ManualSetpointOutput *setpoint,
								 s32 h_q16, s32 v_up_q16, u8 vert_valid,
								 u32 dt_ticks,
								 AltitudeMcPosControlOutput *out);

#endif /* ALTITUDE_MC_POS_CONTROL_H */
