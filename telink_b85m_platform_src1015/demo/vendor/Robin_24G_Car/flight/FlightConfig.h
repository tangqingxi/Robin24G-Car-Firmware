#ifndef FLIGHT_CONFIG_H
#define FLIGHT_CONFIG_H

#include <types.h>
#ifndef FLIGHT_HOST_TEST
#include "app_public_config.h"
#endif
#include "FlightTuning.h"
#include "UserEuler.h"

// 地面维护镜像开关：1=只发 0x269A 原始六轴帧，0=姿态台架。
// 维护镜像用 -DC_MAINT_269A_EN=1 单独构建，源码不需要改。
#ifndef C_MAINT_269A_EN
#define C_MAINT_269A_EN 0
#endif

// 遥控输入联调镜像开关：1=只跑 2.4G 收包 + 通道映射 + 低频串口观察。
#ifndef C_RC_BRINGUP_EN
#define C_RC_BRINGUP_EN 0
#endif

// 标准机载飞控：200 Hz 控制拍，垂向估计/控制接入。
// 0=台架姿态/六轴入口，不启动电机。
#ifndef C_FLIGHT_CONTROL_EN
#define C_FLIGHT_CONTROL_EN 0
#endif

// 温补气压链路：1=启用 BaroMeasure、零点和 HB、垂向估计与 B6/K6 遥测。
#ifndef C_FLIGHT_BARO_EN
#define C_FLIGHT_BARO_EN 0
#endif

// 联合台架诊断拆成独立构建，默认都关闭；诊断宏不能同时打开。
// 偏航零偏：显式传 -DC_YAW_BIAS_BENCH=1。
// 饱和性能：显式传 -DC_ALLOC_PERF_BENCH=1。
// 姿态估计 Kp 在线对比：显式传 -DC_ATT_KP_BENCH=1。
#ifndef C_YAW_BIAS_BENCH
#define C_YAW_BIAS_BENCH 0
#endif
#ifndef C_ALLOC_PERF_BENCH
#define C_ALLOC_PERF_BENCH 0
#endif
#ifndef C_ATT_KP_BENCH
#define C_ATT_KP_BENCH 0
#endif
// 带桨台架子模式：必须同时打开 C_ATT_KP_BENCH；电机只受手动油门控制。
#ifndef C_ATT_KP_MOTOR_ON
#define C_ATT_KP_MOTOR_ON 0
#endif
// 正式飞控的拆桨台架 UART 遥测；诊断构建各自使用专用帧，默认关闭。
#ifndef C_FLIGHT_THRUST_TELEM
#if C_FLIGHT_CONTROL_EN && !C_YAW_BIAS_BENCH && !C_ALLOC_PERF_BENCH 	&& !C_ATT_KP_BENCH
#define C_FLIGHT_THRUST_TELEM 1
#else
#define C_FLIGHT_THRUST_TELEM 0
#endif
#endif

// 飞控公共时间常量。所有时间仍以 tick 计，毫秒超时只在边界换算。
#define FLIGHT_PERIOD_TICKS        (CLOCK_SYS_CLOCK_HZ / FLIGHT_LOOP_HZ)
#define FLIGHT_PERIOD_US           (1000000u / FLIGHT_LOOP_HZ)
#define FLIGHT_TICKS_PER_MS        (CLOCK_SYS_CLOCK_HZ / 1000)
#define FLIGHT_TICKS_PER_100US     (CLOCK_SYS_CLOCK_HZ / 10000)
#define FLIGHT_TICKS_PER_US        (CLOCK_SYS_CLOCK_HZ / 1000000)

// 遥控超时保持原毫秒数，不随控制周期缩放。
#define FLIGHT_CMD_TIMEOUT_TICKS   ((u32)FLIGHT_CMD_TIMEOUT_MS * FLIGHT_TICKS_PER_MS)
#define FLIGHT_LINK_TIMEOUT_TICKS  ((u32)FLIGHT_LINK_TIMEOUT_MS * FLIGHT_TICKS_PER_MS)

#define FLIGHT_INIT_STILL_TICKS    ((u32)C_ATT_INIT_STILL_US * FLIGHT_TICKS_PER_US)

#if C_FLIGHT_CONTROL_EN && C_FLIGHT_BARO_EN \
	&& (C_BARO_SAMPLE_HZ != 64 || C_BARO_OSR != 8)
#error "机载飞控的垂向链路只允许 64 Hz/OSR8 温补压力"
#endif

#if (C_YAW_BIAS_BENCH && C_ALLOC_PERF_BENCH) 	|| (C_ATT_KP_BENCH && (C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH))
#error "台架诊断是独立构建，不能同时打开多个诊断宏"
#endif

#if C_ATT_KP_MOTOR_ON && !C_ATT_KP_BENCH
#error "C_ATT_KP_MOTOR_ON 需要同时打开 C_ATT_KP_BENCH"
#endif

#if (C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH || C_ATT_KP_BENCH) 	&& !C_FLIGHT_CONTROL_EN
#error "台架诊断构建需要机载飞控"
#endif

#endif /* FLIGHT_CONFIG_H */
