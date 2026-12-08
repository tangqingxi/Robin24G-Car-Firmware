#ifndef BARO_PWM_LINEAR_COMP_H
#define BARO_PWM_LINEAR_COMP_H

#include <types.h>

/*
 * 桨风线性压力补偿。
 *
 * 输入：FlightSafety 之后的四路实际 PWM。
 * 公式：ΔP = 0.062 × 四路平均 PWM，单位 Pa。
 * 定点：压力统一用 0.1 Pa；四路 PWM 和为 sum 时，
 *       补偿计数 = (sum × 31 + 100) / 200，四舍五入。
 * 60/190/330 PWM 分别约扣 3.7/11.8/20.5 Pa。
 * 现有数据覆盖 0–330 PWM，高于 330 属于线性外推。
 * 正式基线默认开启；显式 -DC_BARO_PWM_LINEAR_COMP=0 时 Apply
 * 原样返回压力，用作关闭回退。
 */
u32 BaroPwmLinearComp_Counts(const u16 pwm[4]);
s32 BaroPwmLinearComp_Apply(s32 pressure_01pa, const u16 pwm[4]);

#endif /* BARO_PWM_LINEAR_COMP_H */
