#ifndef BARO_PWM_COMP_H
#define BARO_PWM_COMP_H

#include <types.h>

/*
 * 桨风压力补偿（试验）。
 *
 * 输入：芯片温补后的压力（0.1 Pa）和四路实际输出 PWM。
 * 处理：第一版取四路 PWM 平均值，查 FlightTuning.h 的分段线性表，
 *       得到电机引起的压力偏差；补偿压力 = 温补压力 - 偏差。
 * 接入点：BaroHb 的取零和 HB 换算之前，取零与运行时同一口径。
 * 关闭 C_BARO_PWM_COMP 时 Apply 原样返回压力，行为与基线一致。
 */
u16 BaroPwmComp_PwmAvg(const u16 pwm[4]);
s32 BaroPwmComp_Apply(s32 pressure_01pa, const u16 pwm[4]);

#endif /* BARO_PWM_COMP_H */
