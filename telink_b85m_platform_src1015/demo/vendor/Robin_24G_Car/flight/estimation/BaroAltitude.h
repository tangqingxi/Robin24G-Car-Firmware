#ifndef BARO_ALTITUDE_H
#define BARO_ALTITUDE_H

#include <types.h>
#include "BaroMeasure.h"

// 第一版定点气压高度：近地面线性换算，1 个 0.1 Pa 约 8.5 mm。
typedef struct __attribute__((aligned(4))) {
	s32 zero_pressure_01pa;
	s32 hb_mm;
	u32 sample_tick;
	u32 sample_sequence;
	u32 zero_count;
	u32 last_sequence;
	u8 zero_ready;
	u8 valid;
} BaroAltitude;

void BaroAltitude_Init(BaroAltitude *a);
// sample_valid 表示调用方已确认 BaroMeasure 样本有效；now 用同一 tick 时基。
u8 BaroAltitude_Update(BaroAltitude *a, const BaroMeasureSample *sample,
					   u32 now, u8 sample_valid);

#endif
