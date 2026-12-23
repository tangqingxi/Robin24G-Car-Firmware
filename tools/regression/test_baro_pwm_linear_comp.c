/*
 * 桨风线性压力补偿主机回归。
 *
 * 输入压力单位 0.1 Pa，PWM 为原始占空比计数（0..400），
 * HB 高度输出单位 mm；补偿量随四路 PWM 均值线性增加。
 * 覆盖：PWM 为零、60/190/330、四路不相等、固定点公式、
 * HB 修正方向、重复样本不累加补偿、原始压力保留，以及补偿后的 HB
 * 进入 5 Hz 高度估计。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightConfig.h"
#include "BaroPwmLinearComp.h"
#include "BaroHb.h"
#include "BaroVerticalEstimate.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static void feed(u32 tick, u32 seq, s32 pressure, const u16 pwm[4])
{
	BaroMeasureSample s;

	memset(&s, 0, sizeof(s));
	s.tick = tick;
	s.sequence = seq;
	s.pressure_01pa = pressure;
	s.raw_temp = 93000;
	s.temp_tick = tick;
	BaroHb_OnSample(tick, &s, pwm);
}

int main(void)
{
	u16 zero[4] = {0, 0, 0, 0};
	u16 pwm60[4] = {60, 60, 60, 60};
	u16 pwm190[4] = {190, 190, 190, 190};
	u16 pwm330[4] = {330, 330, 330, 330};
	u16 mixed[4] = {60, 190, 330, 0};
	s32 raw = 1000000;
	s32 hb_q16;
	s32 hb_mm;
	s32 h;
	s32 vz;
	u32 tick = 0;
	u32 seq = 0;
	u32 now;

	if (BaroPwmLinearComp_Counts(zero) != 0)
		return fail("zero PWM counts");
	if (BaroPwmLinearComp_Counts(pwm60) != 37)
		return fail("60 PWM counts");
	if (BaroPwmLinearComp_Counts(pwm190) != 118)
		return fail("190 PWM counts");
	if (BaroPwmLinearComp_Counts(pwm330) != 205)
		return fail("330 PWM counts");
	if (BaroPwmLinearComp_Counts(mixed) != 90)
		return fail("mixed PWM counts");
	if (BaroPwmLinearComp_Apply(raw, pwm60) != raw - 37)
		return fail("60 PWM apply");
	if (BaroPwmLinearComp_Apply(raw, pwm190) != raw - 118)
		return fail("190 PWM apply");
	if (BaroPwmLinearComp_Apply(raw, pwm330) != raw - 205)
		return fail("330 PWM apply");
	if (BaroPwmLinearComp_Apply(raw, mixed) != raw - 90)
		return fail("mixed apply");

	/* 停桨时先建立零补偿基准；再用 190 PWM 检查补偿后 HB 回到约
	 * 1000 mm，并确认原始压力未被改写。 */
	BaroHb_Init();
	for (int i = 0; i < 520; i++) {
		feed(tick, ++seq, raw, zero);
		tick += CLOCK_SYS_CLOCK_HZ / 64u;
	}
	if (!(BaroHb_GetFlags() & 1)) return fail("zero not ready");
	feed(tick, ++seq, raw, pwm190);
	if (BaroHb_GetPressure01Pa() != raw)
		return fail("raw pressure not preserved");
	BaroHb_GetQ16(&hb_q16);
	hb_mm = BaroHb_Q16ToMM(hb_q16);
	if (hb_mm < 990 || hb_mm > 1015)
		return fail("compensated hb direction");

	/* 同一 seq/tick 的重复样本必须被忽略，否则补偿会被重复扣除。 */
	feed(tick, seq, raw, pwm330);
	BaroHb_GetQ16(&hb_q16);
	if (BaroHb_Q16ToMM(hb_q16) != hb_mm)
		return fail("duplicate applied compensation twice");

	/* 补偿后的 HB 进入 5 Hz 高度低通和 130 点估计。 */
	BaroVerticalEstimate_Init();
	BaroVerticalEstimate_OnSample(tick, seq, hb_q16, BaroHb_GetFlags());
	now = tick;
	{
		u32 vseq = seq;

		for (int i = 0; i < 140; i++) {
			now += FLIGHT_PERIOD_TICKS;
			// 近似 64 Hz 持续采样，保持估计器新鲜度。
			if ((i % 4) == 0) {
				BaroVerticalEstimate_OnSample(now, ++vseq, hb_q16,
											  BaroHb_GetFlags());
			}
			BaroVerticalEstimate_Step(now);
		}
	}
	if (!BaroVerticalEstimate_GetControl(now, &h, &vz, NULL))
		return fail("estimate not ready");
	if (abs(BaroHb_Q16ToMM(h) - hb_mm) > 20)
		return fail("compensated hb not in estimate");

	printf("PASS baro pwm linear comp: 60/190/330=%u/%u/%u counts, "
		   "HB %d mm, estimate %d mm\n",
		   BaroPwmLinearComp_Counts(pwm60),
		   BaroPwmLinearComp_Counts(pwm190),
		   BaroPwmLinearComp_Counts(pwm330), hb_mm,
		   BaroHb_Q16ToMM(h));
	return 0;
}
