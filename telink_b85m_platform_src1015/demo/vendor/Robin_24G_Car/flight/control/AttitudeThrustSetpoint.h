#ifndef ATTITUDE_THRUST_SETPOINT_H
#define ATTITUDE_THRUST_SETPOINT_H

#include <types.h>
#include "ManualSetpoint.h"
#include "Altitude_mc_pos_control.h"

/*
 * 统一姿态与推力给定。
 *
 * 坐标约定：
 *   局部水平坐标系为 NED，向下为正；
 *   机体坐标系为 FRD，+X 指向机头、+Y 指向右侧、+Z 指向机腹。
 *
 * 输出物理量：
 *   q_d：期望姿态四元数，顺序为 [w, x, y, z]，表示从机体坐标系旋转
 *        到局部水平坐标系。无旋转时为 [1.0, 0.0, 0.0, 0.0]。
 *   T_d：沿机体向上方向的总推力，单位 N。
 *   yaw_rate_ff：绕局部水平系向下轴的偏航角速度前馈，单位 rad/s。
 *
 * Stabilized 直接沿用 ManualSetpoint 的姿态、推力和偏航前馈，不读取
 * 垂向估计或 Altitude 输出。Altitude 使用期望加速度：
 *   a_d = [a_N,d, a_E,d, a_D,d]，单位 m/s²，NED 向下为正
 *   u = [0,0,g] − a_d，单位 m/s²，是推力需要提供的加速度
 *   T_d = m × ||u||，m 取自 model.h
 *   b_3,d = u / ||u||，是期望的机体 Z 轴
 *   b_1,d = sign(b_3,d,D) × normalize(y_heading × b_3,d)
 *   b_2,d = b_3,d × b_1,d
 *   q_d = quaternion(R_d = [b_1,d, b_2,d, b_3,d])
 *
 * 其中 y_heading = [−sinψ_d, cosψ_d, 0]，ψ_d 为期望航向；
 * sign 在 b_3,d 的 NED 向下分量为负时取 −1，否则取 +1，使机头
 * 水平投影仍指向期望航向。
 *
 * Altitude 要求 ManualSetpoint 和 AltitudeMcPosControl 同拍有效。
 * 方向解算使用三轴共同缩放的整数范数，推力仍按原始物理范数换算。
 * 零范数、u_D=0、机头水平投影无法确定航向或结果无法表示时，
 * valid=0，并输出单位四元数、零推力和零偏航前馈。
 * 本模块不驱动电机，也不对加速度、倾角或推力再加限幅。
 *
 * 整数字段与物理量的关系：
 *   四元数分量除以 32768 得到无量纲值，整数 32768 表示 1.0；
 *   偏航角速度除以 1024 得到 rad/s，整数 1024 表示 1.0 rad/s；
 *   推力除以 65536 得到 N，整数 65536 表示 1.0 N。
 */

typedef struct __attribute__((aligned(4))) {
	s32 q_d[4];               // 期望姿态四元数 [w,x,y,z]，单位无量纲
	s32 T_d_q16;              // 沿机体向上方向的总推力，单位 N
	s32 yaw_rate_ff_q10;      // 绕 NED 向下轴的偏航角速度前馈，单位 rad/s
	u8 valid;
} AttitudeThrustSetpointOutput;

/*
 * 每个控制拍调用一次。
 * mode=FLIGHT_MODE_STABILIZED 时只读 msp；
 * mode=FLIGHT_MODE_ALTITUDE 时要求 msp 和 alt 同拍有效。
 */
void AttitudeThrustSetpoint_Update(u8 mode,
								   const ManualSetpointOutput *msp,
								   const AltitudeMcPosControlOutput *alt,
								   AttitudeThrustSetpointOutput *out);

#endif /* ATTITUDE_THRUST_SETPOINT_H */
