#ifndef ATTITUDE_ESTIMATE_H
#define ATTITUDE_ESTIMATE_H

#include "types.h"
#include "UserEuler.h"

// 姿态估计状态：四元数、静止初始化窗口、上一帧加速度和积分时间余数。
typedef struct __attribute__((aligned(4))) {
	euler_q_t att;          // 四元数估计器状态（姿态、积分余数、就绪标志）
	s32 prev_acc[3];        // 上一有效样本的机体 FRD 比力，单位 mg（1000 表示 1g）
	s32 still_sum[3];       // 静止窗口内三轴比力累加，单位 mg 计数
	u32 still_ticks;        // 静止窗口累计时长，单位 24 MHz 系统 tick
	u32 still_n;            // 静止窗口内已累计的样本数
	u32 dt_rem;             // 换算 100µs 积分步长后剩下的 tick 余数
	u8 still_prev_ok;       // prev_acc 是否已有有效上一拍
} AttitudeEstimate;

void AttitudeEstimate_Init(AttitudeEstimate *a);
void AttitudeEstimate_Reset(AttitudeEstimate *a);

/*
 * 消费一次有效 IMU 样本：
 *   acc_mg[3]   机体 FRD 比力，单位 mg（1000 表示 1g，静止正放时 Z 轴约 -1000）
 *   gyro_q10[3] 机体 FRD 角速度，单位 rad/s（1024 表示 1 rad/s）
 *   tick        读取成功后的 32 位系统 tick（24 MHz）
 *   dt_ticks    与上一有效样本的间隔，单位系统 tick
 * 返回 1 表示本拍姿态更新成功；返回 0 包括初始化拍和未达到更新条件。
 * 初始化成功的那一拍 IsReady 会变为 1，但本拍 Update 仍返回 0。
 */
u8 AttitudeEstimate_Update(AttitudeEstimate *a, const s32 acc_mg[3],
						   const s32 gyro_q10[3], u32 tick, u32 dt_ticks);

#if C_ATT_KP_BENCH
/* 带显式 Kp 的同款更新：台架三组增益 2.0/6.0/10.0 使用，
 * kp_q15 分别传入 65536/196608/327680（32768 表示 1.0）。 */
u8 AttitudeEstimate_UpdateKp(AttitudeEstimate *a, const s32 acc_mg[3],
							 const s32 gyro_q10[3], u32 tick, u32 dt_ticks,
							 att_i32 kp_q15);
#endif

u8 AttitudeEstimate_IsReady(const AttitudeEstimate *a);
const euler_q_t *AttitudeEstimate_GetState(const AttitudeEstimate *a);
u32 AttitudeEstimate_GetStillN(const AttitudeEstimate *a);
u32 AttitudeEstimate_GetStillTicks(const AttitudeEstimate *a);

#endif /* ATTITUDE_ESTIMATE_H */
