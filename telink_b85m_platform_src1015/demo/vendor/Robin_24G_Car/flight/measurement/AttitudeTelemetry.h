#ifndef ATTITUDE_TELEMETRY_H
#define ATTITUDE_TELEMETRY_H

#include <types.h>
#include "UserEuler.h"

void AttitudeTelemetry_Init(u32 now);
// 每个控制拍调用，只有本拍姿态有效且允许发送时才传入四元数。
void AttitudeTelemetry_Service(u32 now, const euler_q_t *att);

#endif
