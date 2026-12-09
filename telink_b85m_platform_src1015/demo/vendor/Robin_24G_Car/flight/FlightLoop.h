#ifndef FLIGHT_LOOP_H
#define FLIGHT_LOOP_H

#include "FlightConfig.h"
#include "ManualSetpoint.h"
#include "Altitude_mc_pos_control.h"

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
/* 当前飞行模式；供主机回归和地面工具读取。 */
unsigned char FlightLoop_GetMode(void);

/* 当前拍手动给定；供后续控制器读取，只读，不改变控制行为。 */
const ManualSetpointOutput *FlightLoop_GetManualSetpoint(void);

/* 当前拍 Altitude 垂向加速度给定；Stabilized 或失效时 valid=0。 */
const AltitudeMcPosControlOutput *FlightLoop_GetAltitudeControl(void);

#endif /* FLIGHT_LOOP_H */
