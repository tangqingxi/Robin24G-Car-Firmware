#ifndef BARO64_EST_H
#define BARO64_EST_H

#include <types.h>
#include "BaroMeasure.h"

/*
 * 64 Hz 纯气压高度/垂速估计。
 *
 * 只消费 BaroMeasure 的新有效温补样本：8 s 静置零点、HB、高度低通、
 * 差分后 2.0 s 垂速低通。纯诊断版高度 τ=500 ms，K3 定高候选 τ=3000 ms。
 * 内部统一 Q16 SI（m、m/s），B6 只输出整 mm。
 */
void Baro64Est_Init(u32 now);
void Baro64Est_OnSample(u32 now, const BaroMeasureSample *sample);
void Baro64Est_Service(u32 now, const u16 pwm[4]);
void Baro64Est_GetQ16(s32 *hb_q16, s32 *h_q16, s32 *vz_q16);

/* B6 相同的 Q16→整 mm/mm/s 对称舍入，供电机诊断帧复用。 */
s32 Baro64Est_Q16ToMM(s32 q16);

/* B6 状态位：bit0 零点已建立，bit1 有效，bit2 过期，bit3 恢复。 */
u8 Baro64Est_GetFlags(void);

/*
 * 控制入口用当前控制拍 tick 取估计值：
 *   h_q16、vz_q16 为当前滤波高度/垂速（向上为正）；
 *   sample_tick 为最后一条有效压力样本的板端 tick；
 * 返回 1 表示零点已建立且样本年龄未超过 C_BARO_MAX_AGE_MS。
 * 年龄用无符号 tick 差计算，覆盖 32 位 tick 回绕。
 */
u8 Baro64Est_GetControl(u32 now, s32 *h_q16, s32 *vz_q16, u32 *sample_tick);

#endif /* BARO64_EST_H */
