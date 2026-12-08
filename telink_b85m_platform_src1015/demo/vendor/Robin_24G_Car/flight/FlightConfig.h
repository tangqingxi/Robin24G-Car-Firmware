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

// 桨风压力测量：1=每个有效压力样本追加一条 PM 测量帧，默认关闭。
// 只增加遥测，不改变取零、HB、估计、控制或 K3 行为。
#ifndef C_BARO_PWM_MEASURE
#define C_BARO_PWM_MEASURE 0
#endif

// 桨风线性压力补偿：ΔP = 0.062 × 四路平均 PWM（Pa）。
// 正式机载基线在飞控气压链路下默认开启；显式传入
// -DC_BARO_PWM_LINEAR_COMP=0 可关闭回退。开启后在取零和 HB 换算之前，
// 用 FlightSafety 之后的四路实际 PWM 修正芯片温补压力。
#ifndef C_BARO_PWM_LINEAR_COMP
#if C_FLIGHT_CONTROL_EN && C_FLIGHT_BARO_EN
#define C_BARO_PWM_LINEAR_COMP 1
#else
#define C_BARO_PWM_LINEAR_COMP 0
#endif
#endif

// 飞控公共时间常量。所有时间仍以 tick 计，毫秒超时只在边界换算。
#define FLIGHT_PERIOD_TICKS        (CLOCK_SYS_CLOCK_HZ / FLIGHT_LOOP_HZ)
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

#if C_BARO_PWM_MEASURE && (!C_FLIGHT_CONTROL_EN || !C_FLIGHT_BARO_EN)
#error "C_BARO_PWM_MEASURE 必须走正常飞控气压链路"
#endif

#if C_BARO_PWM_LINEAR_COMP && (!C_FLIGHT_CONTROL_EN || !C_FLIGHT_BARO_EN)
#error "C_BARO_PWM_LINEAR_COMP 必须走正常飞控气压链路"
#endif

#endif /* FLIGHT_CONFIG_H */
