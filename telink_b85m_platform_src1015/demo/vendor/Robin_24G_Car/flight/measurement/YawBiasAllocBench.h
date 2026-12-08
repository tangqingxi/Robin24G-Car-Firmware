#ifndef YAW_BIAS_ALLOC_BENCH_H
#define YAW_BIAS_ALLOC_BENCH_H

#include "FlightConfig.h"

#if C_YAW_BIAS_ALLOC_BENCH

#include "MotorMixer.h"

/* 诊断模式：0=关闭，1=偏航陀螺零偏测量，2=持续饱和性能测量。 */
#define YB_MODE_OFF          0
#define YB_MODE_YAW_BIAS     1
#define YB_MODE_SAT_PERF     2

/* 遥控器“微调”键位；只在上锁时用于进入/切换诊断模式。 */
#define YB_ENTRY_KEY         0x0008u

/* 偏航零偏测量的四路等 PWM 档位和时序；测试可覆盖。 */
#ifndef YB_YAW_PWM_LOW
#define YB_YAW_PWM_LOW       176u
#endif
#ifndef YB_YAW_PWM_HIGH
#define YB_YAW_PWM_HIGH      230u
#endif
#ifndef YB_YAW_STOP_MS
#define YB_YAW_STOP_MS       3000u
#endif
#ifndef YB_YAW_DWELL_MS
#define YB_YAW_DWELL_MS      3000u
#endif
#ifndef YB_YAW_STABLE_MS
#define YB_YAW_STABLE_MS     500u
#endif

/* 诊断帧窗口长度，20 拍 = 100 ms（10 Hz）。 */
#define YB_WINDOW_TICKS      20u

void YawBiasAllocBench_Init(u32 now);
/* 遥控包按键钩子；只有上锁时才允许切换模式。返回 1 表示已消费该键。 */
u8 YawBiasAllocBench_OnKey(u16 key, u8 armed, u32 now);
/* 每拍更新武装状态和偏航零偏测量时序。 */
void YawBiasAllocBench_Service(u32 now, u8 armed);
/* 偏航零偏测量模式输出四路等 PWM；返回 1 表示本拍由诊断模式接管输出。 */
u8 YawBiasAllocBench_GetPwm(u16 pwm[4]);
/* 正常分配器输出记录，用于饱和统计。 */
void YawBiasAllocBench_RecordMix(const MotorMixerOutput *mix);
/* 分配器与整拍计时钩子。 */
void YawBiasAllocBench_TickStart(u32 now);
void YawBiasAllocBench_AllocStart(u32 now);
void YawBiasAllocBench_AllocEnd(u32 now, const MotorMixerOutput *mix);
void YawBiasAllocBench_TickEnd(u32 now, const u16 pwm[4], u16 base_pwm,
							   s32 yaw_target_q10, s16 gyro_z_raw,
							   s32 gyro_z_q10, u8 imu_valid, u8 armed,
							   u16 missed_ticks);

/* 主机回归/交付自检读取。 */
u8 YawBiasAllocBench_GetMode(void);
u8 YawBiasAllocBench_GetPhase(void);
u32 YawBiasAllocBench_GetUartDrop(void);
u32 YawBiasAllocBench_GetSatTicks(void);
u32 YawBiasAllocBench_GetSatMaxRun(void);
u32 YawBiasAllocBench_GetSeg1Ticks(void);
u32 YawBiasAllocBench_GetSeg2Ticks(void);

#endif /* C_YAW_BIAS_ALLOC_BENCH */

#endif /* YAW_BIAS_ALLOC_BENCH_H */
