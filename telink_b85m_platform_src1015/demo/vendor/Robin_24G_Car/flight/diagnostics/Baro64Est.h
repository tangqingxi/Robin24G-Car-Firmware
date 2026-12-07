#ifndef BARO64_EST_H
#define BARO64_EST_H

#include <types.h>
#include "BaroMeasure.h"

/*
 * 64 Hz 纯气压高度/垂速估计。
 *
 * 只消费 BaroMeasure 的新有效温补样本：8 s 静置零点、HB、64 Hz 高度
 * 低通和差分垂速。纯 B6 诊断高度 τ=500 ms；B6/电机诊断用独立参数
 * （默认约 3000/2000 ms）。新 K3 的 200 Hz 反馈改由 Baro200Est 提供。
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


#endif /* BARO64_EST_H */
