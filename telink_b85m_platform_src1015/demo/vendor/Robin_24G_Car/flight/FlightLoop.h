#ifndef FLIGHT_LOOP_H
#define FLIGHT_LOOP_H

#include "FlightConfig.h"
#include "ManualSetpoint.h"
#include "Altitude_mc_pos_control.h"
#include "AttitudeThrustSetpoint.h"
#include "McAttControl.h"
#include "McRateControl.h"
#include "ControlAllocator.h"

void FlightLoop_Init(void);
void FlightLoop_Process(void);
void FlightLoop_PreSampleSafety(void);
void FlightLoop_OnRcPacket(unsigned short thr, unsigned short rot,
						   unsigned short fb, unsigned short lr,
						   unsigned short key);
void FlightLoop_ResetDiagStats(void);
void FlightLoop_GetDiagStatus(unsigned char *armed, unsigned short pwm[4],
							  unsigned short *max_gap_ms,
							  unsigned short *missed_ticks);
/* 当前飞行模式（Stabilized 或 Altitude）；供主机回归和地面工具读取。 */
unsigned char FlightLoop_GetMode(void);

/* 本控制拍的手动给定；仅在 FlightLoop_Process 内更新，调用方只读。 */
const ManualSetpointOutput *FlightLoop_GetManualSetpoint(void);

/* 本控制拍 Altitude 垂向加速度给定；Stabilized 模式或垂向估计失效时 valid=0。 */
const AltitudeMcPosControlOutput *FlightLoop_GetAltitudeControl(void);

/* 本控制拍统一姿态与推力给定；手动给定、高度控制或姿态任一失效时 valid=0。 */
const AttitudeThrustSetpointOutput *FlightLoop_GetAttitudeThrustSetpoint(void);

/* 本控制拍姿态控制器输出：目标机体角速度，单位 rad/s。 */
const McAttControlOutput *FlightLoop_GetMcAttControl(void);

/* 本控制拍角速度控制器输出：三轴目标力矩，单位 N·m。 */
const McRateControlOutput *FlightLoop_GetMcRateControl(void);

/* 本控制拍控制分配输出：前、后、左、右四路目标推力，单位 N。 */
const ControlAllocatorOutput *FlightLoop_GetControlAllocator(void);

#endif /* FLIGHT_LOOP_H */
