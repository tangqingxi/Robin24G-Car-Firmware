#ifndef K3_BARO_H
#define K3_BARO_H

#include <types.h>

#define K3_BARO_N 8u
#define K3_BARO_MAX_AGE_TICKS (2500u * 24000u)

void K3Baro_Init(void);
void K3Baro_Add(s32 h_mm, u32 tick, u32 seq);
// 最新 HB 高度；最近最多 8 条 HB 的因果斜率；过期返回 valid=0。
void K3Baro_Get(u32 now, s32 *h_q16, s32 *vz_q16, u8 *valid);

#endif
