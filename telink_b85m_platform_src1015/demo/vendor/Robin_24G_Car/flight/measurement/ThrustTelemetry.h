#ifndef THRUST_TELEMETRY_H
#define THRUST_TELEMETRY_H

#include "FlightConfig.h"

#if C_FLIGHT_THRUST_TELEM

#include "AttitudeControl.h"

/*
 * 拆桨台架 UART 遥测（FTB + FTA，100 ms 周期，非阻塞）。
 *
 * FTB：模式、解锁、四轴杆量、请求总推力 T（Q16 N）、姿态/偏航目标、
 *      目标/实测角速度、目标力矩、四路实际 PWM、饱和标志、控制最大
 *      耗时、跳拍、UART 漏发，以及 K3 最近一次模式事件的前一拍/首拍
 *      请求总推力。
 * FTA：与 FTB 同一控制拍锁存；按四路实际 PWM 反算总推力、三轴力矩、
 *      与请求值的差额、碰限电机位图和每路已分配推力估算。
 * 上锁停机时 FTA 不把四路 0 记为碰限。
 */
void ThrustTelemetry_Init(u32 now);
void ThrustTelemetry_TickStart(u32 now);
void ThrustTelemetry_TickEnd(u32 now);
void ThrustTelemetry_Service(u32 now, u8 mode, u8 armed,
							 const int cmd[4], s32 total_thrust_q16,
							 const AttitudeControl *ac,
							 const s32 tau_q20[3], const s32 rate_q10[3],
							 const u16 pwm[4], u8 limited, u16 missed,
							 u8 k3_event, s32 k3_prev_total_q16,
							 s32 k3_first_total_q16);

#endif /* C_FLIGHT_THRUST_TELEM */

#endif /* THRUST_TELEMETRY_H */
