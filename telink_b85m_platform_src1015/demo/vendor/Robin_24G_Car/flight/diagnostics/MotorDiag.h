#ifndef MOTOR_DIAG_H
#define MOTOR_DIAG_H

#include <types.h>
#include "UserEuler.h"

/*
 * 无桨电机振动高度诊断。
 *
 * 该模块不采样传感器：它由正常 FlightLoop 在每个 200 Hz 控制拍调用，
 * 复用 FlightLoop 的 IMU、姿态和 BaroMeasure 温补压力样本；只把 α–β
 * 诊断状态、实际四路 PWM 和送入预测的 AZ 送到 UART。
 *
 * 帧与 A 组停转诊断保持一致：BH、BI、BS、BT；另加 BM 帧携带
 * 实际 PWM 与 100 ms AZ 窗均值。C_HEIGHT_EST_Z_DIAG=1 时改为 B3 帧，
 * 只输出 raw/pre-LPF/post-LPF 三路 Z 统计。所有高度/速度/加速度仍用
 * Q16 或 mm，板上向下为正；上位机绘图时再翻成向上为正。
 */
void MotorDiag_Init(void);

/* FlightLoop 每拍在姿态更新后调用；有效 IMU 才送入估计器。 */
void MotorDiag_OnImu(u32 now, u32 tick, u32 dt_ticks,
					 const euler_q_t *q, const s32 acc_mg[3],
					 s32 pre_z_mg, s16 raw_z,
					 const s32 gyr_q10[3], u8 imu_valid, u8 att_ready,
					 u8 armed);

/* BaroMeasure 取得新温补压力样本后调用；模块内部做去重和过期判断。 */
void MotorDiag_OnBaro(u32 now, u32 tick, u32 seq, s32 raw_pressure,
					  s32 pressure_01pa, s32 raw_temp, u32 temp_tick,
					  u8 valid);

/* 控制拍结束、FlightSafety 已写四路 PWM 后调用。 */
void MotorDiag_Service(u32 now, u32 ctrl_entry, u16 missed,
					   const u16 pwm[4], u8 armed);

#endif /* MOTOR_DIAG_H */
