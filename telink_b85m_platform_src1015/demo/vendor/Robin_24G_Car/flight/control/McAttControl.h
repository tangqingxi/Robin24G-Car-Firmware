#ifndef MC_ATT_CONTROL_H
#define MC_ATT_CONTROL_H

#include <types.h>
#include "AttitudeThrustSetpoint.h"

/*
 * 四元数姿态 P 控制。
 *
 * 坐标与方向：
 *   姿态四元数表示从机体坐标系旋转到局部水平坐标系；
 *   角速度轴序为横滚、俯仰、偏航，均为机体 FRD 三轴；
 *   偏航角速度前馈绕局部水平系的向下轴。
 *
 * 算法：
 *   姿态误差四元数 = normalize(conj(当前姿态) ⊗ 期望姿态)
 *   选取最短旋转后，姿态误差角向量 = 2 × 误差四元数矢量部分
 *   期望角速度 = 姿态 P 增益 × 姿态误差角向量
 *                + 当前姿态投影后的偏航角速度前馈
 *
 * 姿态 P 增益单位 s⁻¹，角速度单位 rad/s。角度误差直接用
 * 2 × 误差四元数矢量部分，不调用 arcsin。
 *
 * 上游无效、四元数零范数或结果无法表示时，valid=0 且三轴清零。
 *
 * 整数字段与物理量的关系：
 *   四元数分量除以 32768 得到无量纲值，整数 32768 表示 1.0；
 *   角速度除以 1024 得到 rad/s，整数 1024 表示 1.0 rad/s。
 */

typedef struct __attribute__((aligned(4))) {
	s32 omega_d_q10[3];   // 机体三轴期望角速度，单位 rad/s
	u8 valid;
} McAttControlOutput;

/*
 * 每个姿态更新拍调用一次。
 *   q_est     当前姿态四元数，顺序 [w,x,y,z]
 *   q_valid   1=本拍姿态已更新且有效
 *   sp        AttitudeThrustSetpoint 同拍输出
 *   out       机体三轴期望角速度；失败时清零并置 valid=0
 */
void McAttControl_Update(const s32 q_est[4], u8 q_valid,
						 const AttitudeThrustSetpointOutput *sp,
						 McAttControlOutput *out);

#endif /* MC_ATT_CONTROL_H */
