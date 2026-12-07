/*
 * 桨风压力补偿主机回归。
 *
 * 覆盖：四路 PWM 平均值、分段线性表端点/中间点/超范围、关闭时原样返回，
 * 以及 BaroHb 在取零后对同一压力施加补偿的 HB 变化。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightConfig.h"
#include "BaroPwmComp.h"
#include "BaroHb.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static void sample_at(u32 tick, u32 seq, s32 pressure, const u16 pwm[4])
{
	BaroMeasureSample s;

	memset(&s, 0, sizeof(s));
	s.tick = tick;
	s.sequence = seq;
	s.pressure_01pa = pressure;
	BaroHb_OnSample(tick, &s, pwm);
}

int main(void)
{
	u16 pwm[4] = {190, 190, 190, 190};
	u16 zero[4] = {0, 0, 0, 0};
	s32 raw = 1000000;
	s32 comp;
	u32 tick;
	u32 seq;
	s32 hb_q16;
	s32 hb_mm;

	if (BaroPwmComp_PwmAvg(pwm) != 190) return fail("pwm avg");
	if (BaroPwmComp_PwmAvg((u16[4]){60, 61, 59, 60}) != 60)
		return fail("pwm avg rounding");

	pwm[0] = pwm[1] = pwm[2] = pwm[3] = 0;
	comp = BaroPwmComp_Apply(raw, pwm);
	if (comp != raw) return fail("pwm 0 should not compensate");

	pwm[0] = pwm[1] = pwm[2] = pwm[3] = 60;
	comp = BaroPwmComp_Apply(raw, pwm);
#if C_BARO_PWM_COMP
	if (comp != raw - 42) return fail("pwm 60 table");
#else
	if (comp != raw) return fail("comp disabled at 60");
#endif

	pwm[0] = pwm[1] = pwm[2] = pwm[3] = 100;
	comp = BaroPwmComp_Apply(raw, pwm);
#if C_BARO_PWM_COMP
	if (comp != raw - 84) return fail("pwm 100 interpolation");
#else
	if (comp != raw) return fail("comp disabled at 100");
#endif

	pwm[0] = pwm[1] = pwm[2] = pwm[3] = 190;
	comp = BaroPwmComp_Apply(raw, pwm);
#if C_BARO_PWM_COMP
	if (comp != raw - 165) return fail("pwm 190 table");
#else
	if (comp != raw) return fail("comp disabled at 190");
#endif

	pwm[0] = pwm[1] = pwm[2] = pwm[3] = 400;
	comp = BaroPwmComp_Apply(raw, pwm);
#if C_BARO_PWM_COMP
	if (comp != raw - 218) return fail("pwm above table clamp");
#else
	if (comp != raw) return fail("comp disabled above table");
#endif

	/* BaroHb 集成：停桨取零后，同一压力在 190 PWM 下的 HB 应体现补偿。 */
	BaroHb_Init();
	tick = 0;
	seq = 0;
	for (int i = 0; i < 520; i++) {
		sample_at(tick, ++seq, 1000000, zero);
		tick += CLOCK_SYS_CLOCK_HZ / 64u;
	}
	pwm[0] = pwm[1] = pwm[2] = pwm[3] = 190;
	sample_at(tick, ++seq, 1000000, pwm);
	BaroHb_GetQ16(&hb_q16);
	hb_mm = BaroHb_Q16ToMM(hb_q16);
#if C_BARO_PWM_COMP
	if (hb_mm < 1390 || hb_mm > 1415)
		return fail("baroHb compensated hb");
	printf("PASS baro pwm comp: table, interpolation, clamp, BaroHb HB %d mm\n",
		   hb_mm);
#else
	if (hb_mm != 0) return fail("baroHb disabled hb");
	printf("PASS baro pwm comp: disabled returns baseline HB 0 mm\n");
#endif
	return 0;
}
