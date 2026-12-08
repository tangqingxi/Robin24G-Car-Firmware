#ifndef ATTITUDE_KP_BENCH_H
#define ATTITUDE_KP_BENCH_H

#include "FlightConfig.h"

#if C_ATT_KP_BENCH

#include "AttitudeEstimate.h"
#include "ImuMeasure.h"

/* ATTK v2：95 字节；带桨 v3 追加四路实际 PWM 和解锁状态，共 104 字节。 */
#if C_ATT_KP_MOTOR_ON
#define ATT_KP_BENCH_FRAME_LEN   104u
#else
#define ATT_KP_BENCH_FRAME_LEN   95u
#endif
#define ATT_KP_BENCH_HZ          20u

void AttitudeKpBench_Init(u32 now);
/* 在基线 AttitudeEstimate_Update 之前捕获它本拍使用的 dt 余数/就绪状态。 */
void AttitudeKpBench_BeforeEstimate(const AttitudeEstimate *base, u32 now);
/* 基线更新之后，用同一组输入更新 Kp=1.0/2.0 两组，并记录本拍数据。 */
void AttitudeKpBench_AfterEstimate(const AttitudeEstimate *base,
								   const ImuSample *imu, u8 base_updated);
/* IMU 读取失败：本拍三组和采样有效标志全部清 0。 */
void AttitudeKpBench_MarkInvalid(void);

void AttitudeKpBench_TickStart(u32 now);
/* 约 20 Hz 非阻塞组帧；base 提供 Kp=0.5 组的四元数。 */
void AttitudeKpBench_Service(u32 now, const AttitudeEstimate *base,
							 u16 missed_ticks);
void AttitudeKpBench_TickEnd(u32 now);

/* 主机回归读取。 */
u32 AttitudeKpBench_GetUartDrop(void);
u16 AttitudeKpBench_GetSeq(void);
u16 AttitudeKpBench_GetSkip(void);
u16 AttitudeKpBench_GetTickMaxUs(void);
u16 AttitudeKpBench_GetLongGaps(void);
u8 AttitudeKpBench_GetHavePrev(void);

#if C_ATT_KP_MOTOR_ON
/* 带桨台架：记录安全门之后四路实际 PWM 和解锁状态，随下一帧回传。 */
void AttitudeKpBench_SetPwm(const u16 pwm[4], u8 armed);
#endif

#endif /* C_ATT_KP_BENCH */

#endif /* ATTITUDE_KP_BENCH_H */
