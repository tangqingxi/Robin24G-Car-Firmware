#ifndef YAW_BIAS_ALLOC_BENCH_H
#define YAW_BIAS_ALLOC_BENCH_H

#include "FlightConfig.h"

#if C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH

#include "MotorMixer.h"

/* 诊断帧窗口长度，20 拍 = 100 ms（10 Hz）。 */
#define YB_WINDOW_TICKS      20u

#if C_YAW_BIAS_BENCH
/* 偏航零偏测量：解锁后自动执行 0 → 176 → 0 → 230 → 0 → 176 → 0。 */
#define YB_SEQ_STEPS         7u

#define YB_RUN_WAIT          0u   /* 等待解锁，尚未启动 */
#define YB_RUN_RUNNING       1u   /* 自动档位运行中 */
#define YB_RUN_DONE          2u   /* 一轮完成 */
#define YB_RUN_ABORT         3u   /* 解锁中途退出，未跑完 */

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
#endif /* C_YAW_BIAS_BENCH */

void YawBiasAllocBench_Init(u32 now);
/* 每拍更新解锁状态；偏航零偏构建在这里启动/推进自动档位。 */
void YawBiasAllocBench_Service(u32 now, u8 armed);
/* 分配器与整拍计时钩子；deadline 是下一拍计划开始时刻。 */
void YawBiasAllocBench_TickStart(u32 now, u32 deadline);
void YawBiasAllocBench_TickEnd(u32 now, const u16 pwm[4], u16 base_pwm,
							   s32 yaw_target_q10, s16 gyro_z_raw,
							   s32 gyro_z_q10, u8 imu_valid, u8 armed,
							   u16 missed_ticks);
u32 YawBiasAllocBench_GetUartDrop(void);

#if C_YAW_BIAS_BENCH
/* 偏航零偏构建接管四路等 PWM 输出；返回 1 表示本拍使用诊断输出。 */
u8 YawBiasAllocBench_GetPwm(u16 pwm[4]);
u8 YawBiasAllocBench_GetRunState(void);
u8 YawBiasAllocBench_GetStep(void);
u8 YawBiasAllocBench_GetStepMask(void);
u8 YawBiasAllocBench_GetMissingMask(void);
#endif

#if C_ALLOC_PERF_BENCH
/* 饱和性能构建记录正式分配器输出和计时。 */
void YawBiasAllocBench_RecordMix(const MotorMixerOutput *mix);
void YawBiasAllocBench_AllocStart(u32 now);
void YawBiasAllocBench_AllocEnd(u32 now, const MotorMixerOutput *mix);
u8 YawBiasAllocBench_GetPhase(void);
u32 YawBiasAllocBench_GetSatTicks(void);
u32 YawBiasAllocBench_GetSatMaxRun(void);
u32 YawBiasAllocBench_GetSeg1Ticks(void);
u32 YawBiasAllocBench_GetSeg2Ticks(void);
u32 YawBiasAllocBench_GetOver5Ticks(void);
u32 YawBiasAllocBench_GetDeadlineMissTicks(void);
#endif

#endif /* C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH */

#endif /* YAW_BIAS_ALLOC_BENCH_H */
