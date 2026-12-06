#ifndef BARO_RATE_DIAG_H
#define BARO_RATE_DIAG_H

#include <types.h>
#include "BaroMeasure.h"

/*
 * 气压采样率与控制时序诊断。
 *
 * 在正常 FlightLoop 入口内旁听 BaroMeasure：统计有效新样本、HB 更新、
 * 样本间隔、各阶段耗时和 5 ms 控制拍余量，不改变控制/混控/FlightSafety。
 */
void BaroRateDiag_Init(u32 now);
void BaroRateDiag_OnSample(u32 now, const BaroMeasureSample *sample);
void BaroRateDiag_Begin(u32 now, u32 planned_tick);
void BaroRateDiag_End(u32 now, u32 next_tick, u16 missed_ticks);

#endif /* BARO_RATE_DIAG_H */
