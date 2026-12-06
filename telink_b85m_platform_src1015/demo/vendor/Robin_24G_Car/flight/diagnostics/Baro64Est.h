#ifndef BARO64_EST_H
#define BARO64_EST_H

#include <types.h>
#include "BaroMeasure.h"

/*
 * 64 Hz 纯气压高度/垂速验证。
 *
 * 只消费 BaroMeasure 的新有效温补样本：8 s 静置零点、HB、0.5 s 高度低通、
 * 差分后 2.0 s 垂速低通。内部统一 Q16 SI（m、m/s），B6 只输出整 mm。
 */
void Baro64Est_Init(u32 now);
void Baro64Est_OnSample(u32 now, const BaroMeasureSample *sample);
void Baro64Est_Service(u32 now, const u16 pwm[4]);
void Baro64Est_GetQ16(s32 *hb_q16, s32 *h_q16, s32 *vz_q16);

#endif /* BARO64_EST_H */
