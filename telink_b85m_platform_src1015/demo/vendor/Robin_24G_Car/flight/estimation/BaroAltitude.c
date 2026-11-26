#include "BaroAltitude.h"
#include "FlightConfig.h"

// 起始地面零点样本数；1 Hz 默认 8 个，8 Hz 诊断可用 64 个保持约 8 s。
#ifndef BARO_ALT_ZERO_SAMPLES
#define BARO_ALT_ZERO_SAMPLES 8u
#endif
// 与 BaroMeasure 一致：超过 2.5 s 的样本视为过期。
#define BARO_ALT_MAX_AGE_TICKS (2500u * FLIGHT_TICKS_PER_MS)

void BaroAltitude_Init(BaroAltitude *a)
{
	a->zero_pressure_01pa = 0;
	a->hb_mm = 0;
	a->sample_tick = 0;
	a->sample_sequence = 0;
	a->zero_count = 0;
	a->last_sequence = 0;
	a->zero_ready = 0;
	a->valid = 0;
}

u8 BaroAltitude_Update(BaroAltitude *a, const BaroMeasureSample *sample,
					   u32 now, u8 sample_valid)
{
	s32 delta;
	s32 num;
	s32 rounded;

	a->valid = 0;
	if (!sample_valid || !sample->sequence) {
		return 0;
	}
	// 重复样本不是新读数；缺样按新 sequence 正常处理，不插入伪造样本。
	if (sample->sequence == a->last_sequence) {
		return 0;
	}
	if ((u32)(now - sample->tick) > BARO_ALT_MAX_AGE_TICKS) {
		return 0;
	}

	a->sample_tick = sample->tick;
	a->sample_sequence = sample->sequence;
	a->last_sequence = sample->sequence;

	if (!a->zero_ready) {
		a->zero_pressure_01pa += sample->pressure_01pa;
		a->zero_count++;
		if (a->zero_count >= BARO_ALT_ZERO_SAMPLES) {
			// 四舍五入到 0.1 Pa。
			a->zero_pressure_01pa =
				(a->zero_pressure_01pa + (s32)(a->zero_count / 2))
				/ (s32)a->zero_count;
			a->zero_ready = 1;
		}
		return 0;
	}

	// 高度升高时气压下降，输出负高度；1 个 0.1 Pa 约 8.5 mm。
	// 先用 85/10 的整数乘除，再按最近毫米四舍五入。
	delta = sample->pressure_01pa - a->zero_pressure_01pa;
	num = delta * 85;
	rounded = num / 10;
	if (num % 10 >= 5) {
		rounded++;
	} else if (num % 10 <= -5) {
		rounded--;
	}
	a->hb_mm = rounded;
	a->valid = 1;
	return 1;
}
