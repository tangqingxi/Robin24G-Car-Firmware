#ifndef FLIGHT_LOOP_H
#define FLIGHT_LOOP_H

#include "FlightConfig.h"

// 飞行模式：本轮只维护状态和串口回显，不接入任何控制量。
#define FLIGHT_MODE_STABILIZED  0u
#define FLIGHT_MODE_ALTITUDE    1u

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

#endif /* FLIGHT_LOOP_H */
