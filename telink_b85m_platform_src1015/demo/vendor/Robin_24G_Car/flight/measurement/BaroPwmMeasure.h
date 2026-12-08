#ifndef BARO_PWM_MEASURE_H
#define BARO_PWM_MEASURE_H

#include <types.h>
#include "BaroMeasure.h"

/*
 * 桨风压力测量 PM 帧。
 *
 * 每个有效压力样本记录：pressure_tick、压力序号、芯片温补压力
 * p_01pa（0.1 Pa）、四路安全层实际 PWM、HB、估计高度/垂速、原始温度
 * raw_temp、温度 tick 和累计丢帧数。
 * PWM 在消费该压力样本的控制拍锁存；ctrl_tick 就是该控制拍，
 * age_us = ctrl_tick - pressure_tick，用于检查换档对齐误差。
 * 只做测量，不改变取零、HB、估计、控制或 K3 行为。
 */
void BaroPwmMeasure_Init(void);
void BaroPwmMeasure_OnSample(u32 now, const BaroMeasureSample *sample,
							 const u16 pwm[4], s32 hb_q16, s32 h_q16,
							 s32 vz_q16, u8 hb_flags, u8 armed);
/* 上一帧未发出时，每个控制拍重试；不阻塞控制拍。 */
void BaroPwmMeasure_Service(void);
u32 BaroPwmMeasure_GetDrop(void);

#endif /* BARO_PWM_MEASURE_H */
