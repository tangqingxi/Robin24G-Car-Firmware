#ifndef BARO_TELEMETRY_H
#define BARO_TELEMETRY_H

#include <types.h>

/*
 * B6 UART 遥测。
 *
 * 保留现有 B6 协议：温补压力、HB、时间戳和四路实际 PWM。B6 专用的
 * 旧高度/垂速滤波已移除，h_mm/vz_mm_s 两列固定为 0 以保持字段兼容；
 * 闭环高度/垂速看 K6。
 */
void BaroTelemetry_Init(u32 now);
void BaroTelemetry_Service(u32 now, const u16 pwm[4]);

#endif /* BARO_TELEMETRY_H */
