#ifndef FLIGHT_LOOP_H
#define FLIGHT_LOOP_H

#include "FlightConfig.h"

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
/* 读取当前拍目标角加速度（Q16 rad/s²）和目标力矩（Q20 N·m）；只诊断，不改变控制。 */
void FlightLoop_GetRateTorqueDiag(s32 alpha_cmd[3], s32 tau_cmd[3],
								  unsigned char *inertia_valid,
								  unsigned char *tau_calibrated);

#endif /* FLIGHT_LOOP_H */
