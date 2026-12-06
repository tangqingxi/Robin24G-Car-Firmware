#ifndef ALPHA_BETA_ALT_H
#define ALPHA_BETA_ALT_H

#include <types.h>

/*
 * α–β 垂直高度估计器（小飞机台架候选）。
 *
 * 坐标与量纲：
 *   - 高度 h_fused/h_out/h_pred：Q16 米，向下为正；
 *   - 垂速 vz/v_pred：Q16 m/s，向下为正；
 *   - 垂直加速度 az：Q16 m/s²，向下为正；
 *   - 气压高度 HB：毫米，由 0.1 Pa 压力差按 8.5 mm/0.1 Pa 换算，
 *     向下为正（与 BaroAltitude 一致）；
 *   - 时间：24 MHz 板端 tick，所有 dt 用实际 tick 差，不假定固定周期。
 *
 * 估计器自己完成 32 点静置气压零点、固定 AZ 零偏标定、预测、α–β 修正、
 * 输出高度跟踪、气压过期/恢复。调用方只负责采样、姿态和串口遥测。
 */
typedef struct {
	s32 h_fused_q16;
	s32 h_out_q16;
	s32 vz_q16;
	s32 h_pred_q16;
	s32 v_pred_q16;
	s32 b_fixed_q16;
	s32 b_online_q16;
	s32 az_raw_q16;
	s32 az_used_q16;
	s32 hb_mm;
	s32 residual_mm;
	u32 hb_tick;
	u32 hb_seq;
	u32 dt_baro_ticks;
	u32 dt_imu_ticks;
	u32 zero_n;
	u32 fusion_n;
	u32 reopen_n;
	u32 stale_n;
	u32 duplicate_n;
	u8  zero_ready;
	u8  bias_ready;
	u8  ready;
	u8  valid;
	u8  baro_expired;
	u8  hb_valid;
	u8  imu_gap;
	u8  still;
	u8  az_valid;
} AlphaBetaAltOut;

void AlphaBetaAlt_Init(void);

/* 每拍 IMU 调用；valid=0 或长间隔时只维护标定窗口，不做预测。 */
void AlphaBetaAlt_OnImu(u32 now, u32 tick, u32 dt_ticks, s32 az_raw_q16,
						u8 valid, u8 att_ready, u8 still);

/* 每条新压力样本调用；pressure_01pa 为 0.1 Pa 定点值。 */
void AlphaBetaAlt_OnBaro(u32 now, u32 tick, u32 seq, s32 pressure_01pa,
						 u8 valid, u8 still);

/* 取当前输出；now 用于判断气压/IMU 过期。 */
void AlphaBetaAlt_Get(u32 now, AlphaBetaAltOut *out);

#ifdef ALPHA_BETA_ALT_HOST_TEST
/* 主机回归用：返回 tau_out 跟踪系数 Q16，便于和浮点参考对照。 */
u32 AlphaBetaAlt_TestOutputCoef(u32 dt_ticks);
#endif

#endif /* ALPHA_BETA_ALT_H */
