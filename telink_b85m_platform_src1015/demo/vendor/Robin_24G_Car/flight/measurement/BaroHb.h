#ifndef BARO_HB_H
#define BARO_HB_H

#include <types.h>
#include "BaroMeasure.h"

/*
 * 64 Hz 温补气压零点与 HB。
 *
 * 只消费 BaroMeasure 的新有效温补样本：开机静置建立零点，之后把
 * 温补压力差换算成未滤波 HB。高度/垂速闭环由 BaroVerticalEstimate 提供；
 * 本模块不再维护 B6 专用的旧高度和垂速滤波。
 * 内部 Q16 SI（m），B6 输出时再转整 mm。
 */

/* B6 状态位：bit0 零点已建立，bit1 有效，bit2 过期，bit3 恢复。 */
#define BARO_HB_FLAG_ZERO      0x01u
#define BARO_HB_FLAG_VALID     0x02u
#define BARO_HB_FLAG_EXPIRED   0x04u
#define BARO_HB_FLAG_RECOVER   0x08u

void BaroHb_Init(void);
void BaroHb_OnSample(u32 now, const BaroMeasureSample *sample,
					 const u16 pwm[4]);
/* 每个控制拍调用一次；用于在无新样本时标记过期。 */
void BaroHb_Service(u32 now);

void BaroHb_GetQ16(s32 *hb_q16);
u8 BaroHb_GetFlags(void);
u8 BaroHb_HasSample(void);
s32 BaroHb_GetPressure01Pa(void);
u32 BaroHb_GetSampleTick(void);
u32 BaroHb_GetDtMs(void);

/* Q16 米对称舍入成整毫米，供 B6 遥测使用。 */
s32 BaroHb_Q16ToMM(s32 q16);

#endif /* BARO_HB_H */
