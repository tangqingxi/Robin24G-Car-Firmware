#ifndef BARO200_EST_H
#define BARO200_EST_H

#include <types.h>

/*
 * K3 200 Hz 气压估计（C_BARO64_K3_200）。
 *
 * 64 Hz 温补压力样本只提供最新 HB；200 Hz 每个控制拍：
 *   HB → 10 Hz 高度低通 → 相邻控制拍高度差分 / 实际 dt → 3 Hz 垂速低通。
 * 首个有效样本/超时恢复：高度对齐 HB、垂速清零；失效样本清零等待恢复。
 * 内部 Q16 SI：m、m/s，向上为正。Baro200Est_Init 按 FlightTuning.h 的
 * Hz 入口和 200 Hz 数字 -3 dB 定义生成 Q16 alpha；逐拍全部定点。
 */
void Baro200Est_Init(void);
void Baro200Est_OnSample(u32 sample_tick, u32 seq, s32 hb_q16,
						 u8 est_flags);

/* 每个 200 Hz 控制拍调用一次；新样本首次参与本拍，无新样本时保持最近 HB。 */
void Baro200Est_Step(u32 now);

/* 当前控制拍读取同拍结果；返回 1 表示已对齐且样本年龄未过期。 */
u8 Baro200Est_GetControl(u32 now, s32 *h_q16, s32 *vz_q16,
						 u32 *sample_tick);

/* 主机测试读取当前状态/系数；不参与飞控控制。 */
void Baro200Est_GetQ16(s32 *h_q16, s32 *vz_q16);
void Baro200Est_GetAlphaQ16(s32 *height_alpha_q16,
							s32 *vz_alpha_q16);

#endif /* BARO200_EST_H */
