#include "FlightConfig.h"
#include "BaroPwmLinearComp.h"

u32 BaroPwmLinearComp_Counts(const u16 pwm[4])
{
	u32 sum = (u32)pwm[0] + pwm[1] + pwm[2] + pwm[3];

	/* 四路 PWM 和为 sum，平均值为 sum/4。
	 * ΔP = 0.062 × (sum/4) Pa = 0.62 × (sum/4) 个 0.1 Pa 计数
	 * = 0.155 × sum = 31/200 × sum；加 100 做四舍五入。
	 * sum * 31 用 32 位。 */
	return (sum * 31u + 100u) / 200u;
}

s32 BaroPwmLinearComp_Apply(s32 pressure_01pa, const u16 pwm[4])
{
#if C_BARO_PWM_LINEAR_COMP
	return pressure_01pa - (s32)BaroPwmLinearComp_Counts(pwm);
#else
	(void)pwm;
	return pressure_01pa;
#endif
}
