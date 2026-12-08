#ifndef RATE_TORQUE_H
#define RATE_TORQUE_H

#include "FlightConfig.h"

/*
 * 角速度环 → 目标角加速度 → 目标力矩（第一版接口）。
 *
 * 坐标与单位：
 *   - 机体系沿用 FRD，三轴顺序为 roll、pitch、yaw；
 *   - 输入 target_q10/gyro_q10 为 Q10 rad/s，与 RateControl 使用同一拍样本；
 *   - 中间量 alpha_cmd 为 Q16 rad/s²（1 LSB = 1/65536 rad/s²）；
 *   - 输出 tau_cmd 为 Q20 N·m（1 LSB = 1/1048576 N·m）。
 *
 * 第一版模型：
 *   - 角速度误差 eω = ω目标 − ω实测，单位 rad/s；
 *   - 纯 P：α = Kp·eω，Kp 单位 1/s，使用 FlightTuning.h 的
 *     FLIGHT_ALPHA_KP_*_Q16，独立于原 RateControl 纠偏增益；
 *   - 惯量按主轴解耦：τ = diag(Ixx, Iyy, Izz)·α，只实现 τ = J·α；
 *   - 产物只作为目标力矩接口，不参与现有 MotorMixer 的 PWM 输出。
 *
 * 标定状态：
 *   - 三轴惯量来自 flight/model.h，是模型估算值而非实机测量值；
 *   - tau_calibrated=0 表示 τ 未标定，数值只用于接口联调和主机回归；
 *   - 任一主轴惯量不大于 0 时 inertia_valid=0，tau_cmd 全部清零。
 */
typedef struct __attribute__((aligned(4))) {
	s32 alpha_cmd[3];       // 目标角加速度，Q16 rad/s²
	s32 tau_cmd[3];         // 目标力矩，Q20 N·m
	unsigned char inertia_valid;   // 1=三轴惯量均大于 0
	unsigned char tau_calibrated;  // 1=惯量来自实机标定；当前默认 0
} RateTorque;

void RateTorque_Init(RateTorque *rt);
/* 与 RateControl_Update 使用同一拍目标角速度和陀螺实测角速度。 */
void RateTorque_Update(RateTorque *rt, const int target_q10[3],
					   const int gyro_q10[3]);
/* 失联、急停或控制无效时清零 α 和 τ，保留惯量有效性/标定标志。 */
void RateTorque_ClearOutputs(RateTorque *rt);

#endif /* RATE_TORQUE_H */
