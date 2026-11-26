#include <stdio.h>
#include "BaroAltitude.h"
#include "AltHold.h"

int main(void)
{
	BaroAltitude alt;
	BaroMeasureSample s;
	AltHold a;
	u32 tick = 0;
	int i, active = 0;

	BaroAltitude_Init(&alt);
	AltHold_Init(&a);
	s.pressure_01pa = 1015000;
	s.raw_pressure = 0;
	s.raw_temp = 0;
	s.temp_tick = 0;
	s.sequence = 1;
	s.tick = 0;
	for (i = 0; i < 32; i++) {
		s.tick = tick;
		(void)BaroAltitude_Update(&alt, &s, tick, 1);
		s.sequence++;
		tick += 6000000u;
	}
	if (!alt.zero_ready) return 1;
	(void)AltHold_Update(&a, 1, 1, 1, 1, 0, 0, 300);
	if (a.mode != ALT_HOLD_ACTIVE) return 1;

	// 4 Hz 新样本，其余拍重复序号；连续 1000 拍约 5 秒。
	for (i = 0; i < 1000; i++) {
		u32 hb_age;
		u8 alt_ok;
		if ((i % 50) == 0) {
			s.tick = tick;
			(void)BaroAltitude_Update(&alt, &s, tick, 1);
			s.sequence++;
		}
		hb_age = tick - alt.sample_tick;
		alt_ok = (alt.zero_ready && alt.sample_sequence
				  && hb_age <= 2500u * 24000u) ? 1u : 0u;
		(void)AltHold_Update(&a, 0, 1, 1, alt_ok, 0, 0, 300);
		tick += 120000u;
	}
	if (a.mode != ALT_HOLD_ACTIVE) return 1;
	active = 1;
	// 停止发布 HB，超过 2.5 秒后必须退出。
	for (i = 0; i < 600; i++) {
		u32 hb_age = tick - alt.sample_tick;
		u8 alt_ok = (alt.zero_ready && alt.sample_sequence
					 && hb_age <= 2500u * 24000u) ? 1u : 0u;
		(void)AltHold_Update(&a, 0, 1, 1, alt_ok, 0, 0, 300);
		tick += 120000u;
	}
	if (!active || a.mode != ALT_HOLD_OFF
		|| a.exit_reason != ALT_HOLD_EXIT_ALT_INVALID)
		return 1;
	printf("PASS alt chain: 5s hold across 4Hz steps/duplicates, HB age exit\n");
	return 0;
}
