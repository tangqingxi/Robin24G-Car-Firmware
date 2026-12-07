#include "FlightConfig.h"
#include "FlightTuning.h"
#include "BaroPwmComp.h"

typedef struct {
	u16 pwm;        /* 四路实际 PWM 平均值 */
	s16 delta_01pa; /* 压力偏差，0.1 Pa；正=电机使读数升高 */
} BaroPwmCompPoint;

#if C_BARO_PWM_COMP
static const BaroPwmCompPoint s_points[] = C_BARO_PWM_COMP_TABLE;
#define BARO_PWM_COMP_POINTS \
	(sizeof(s_points) / sizeof(s_points[0]))

/* 分段线性插值；超出表范围时按端点保持。 */
static s32 baro_pwm_comp_delta(u16 pwm)
{
	u16 i;

	if (pwm <= s_points[0].pwm) {
		return s_points[0].delta_01pa;
	}
	for (i = 1; i < BARO_PWM_COMP_POINTS; i++) {
		u16 p0 = s_points[i - 1].pwm;
		u16 p1 = s_points[i].pwm;
		s32 d0 = s_points[i - 1].delta_01pa;
		s32 d1 = s_points[i].delta_01pa;

		if (pwm <= p1) {
			u16 span = (u16)(p1 - p0);
			s32 num = (s32)(pwm - p0) * (d1 - d0);

			if (!span) return d1;
			return d0 + (num + span / 2) / span;
		}
	}
	return s_points[BARO_PWM_COMP_POINTS - 1].delta_01pa;
}
#endif

u16 BaroPwmComp_PwmAvg(const u16 pwm[4])
{
	u32 sum = (u32)pwm[0] + pwm[1] + pwm[2] + pwm[3];

	return (u16)((sum + 2u) / 4u);
}

s32 BaroPwmComp_Apply(s32 pressure_01pa, const u16 pwm[4])
{
#if C_BARO_PWM_COMP
	u16 pwm_avg = BaroPwmComp_PwmAvg(pwm);

	/* 偏差为正表示电机让压力读数偏高，补偿时减掉。 */
	return pressure_01pa - baro_pwm_comp_delta(pwm_avg);
#else
	(void)pwm;
	return pressure_01pa;
#endif
}
