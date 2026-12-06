#ifndef FLIGHT_CONFIG_H
#define FLIGHT_CONFIG_H

#include <types.h>
#ifndef FLIGHT_HOST_TEST
#include "app_public_config.h"
#endif
#include "FlightTuning.h"
#include "UserEuler.h"

// 地面维护镜像开关：1=只发 0x269A 原始六轴帧，0=姿态台架；
// 维护镜像用 -DC_MAINT_269A_EN=1 单独构建，源码不需要改。
#ifndef C_MAINT_269A_EN
#define C_MAINT_269A_EN 0
#endif

// 遥控输入联调镜像开关：1=只跑 2.4G 收包 + 通道映射 + 低频串口观察。
#ifndef C_RC_BRINGUP_EN
#define C_RC_BRINGUP_EN 0
#endif

// 飞控构建开关：1=FlightLoop 200 Hz；0=台架姿态/六轴入口，不启动电机。
#ifndef C_FLIGHT_CONTROL_EN
#if defined(C_RC_LOOP_400_EN)
#define C_FLIGHT_CONTROL_EN C_RC_LOOP_400_EN
#else
#define C_FLIGHT_CONTROL_EN 0
#endif
#endif

// 地面气压 BDT 诊断构建开关：默认关闭，独立构建时置 1。
#ifndef C_BARO_BDT_DIAG
#define C_BARO_BDT_DIAG 0
#endif
#ifndef C_BARO_FIXED_BDT_DIAG
#define C_BARO_FIXED_BDT_DIAG 0
#endif
#ifndef C_BARO_TEMP_BDT_DIAG
#define C_BARO_TEMP_BDT_DIAG 0
#endif

// 正常飞行的气压测量候选开关，独立于写 Flash 的地面诊断。
#ifndef C_FLIGHT_TIMING_DIAG
#define C_FLIGHT_TIMING_DIAG 0

#ifndef C_AZ_HB_DIAG
#define C_AZ_HB_DIAG 0
#endif
#endif

#ifndef C_ALT_CURVE_UART
#define C_ALT_CURVE_UART 0
#endif
#ifndef C_AUTO_ALT
#define C_AUTO_ALT 0
#endif
#ifndef C_TWO_STAGE_K3
#define C_TWO_STAGE_K3 0
#endif
#ifndef C_TWO_STAGE_DIAG
#define C_TWO_STAGE_DIAG 0
#endif
#ifndef C_K3_DIAG
#define C_K3_DIAG 0
#endif
#ifndef C_STATE_STATS
#define C_STATE_STATS 0
#endif
#ifndef C_AZ_SAMPLE_IMAGE
#define C_AZ_SAMPLE_IMAGE 0
#endif
#ifndef C_FLIGHT_BARO_EN
#define C_FLIGHT_BARO_EN 0
#endif

// 原始气压 UART 台架诊断：默认关闭，独立构建时置 1。
// 该模式只读 LPC2623 压力通道，不进入飞控、遥控、姿态或高度估计链路。
#ifndef C_BARO_RAW_UART_DIAG
#define C_BARO_RAW_UART_DIAG 0
#endif

// 原始气压 + 定点温补逐样本对照诊断：默认关闭，独立构建时置 1。
// 该模式只读 LPC2623 压力/温度并发送 BC1 文本，不进入飞控等链路。
#ifndef C_BARO_COMP_UART_DIAG
#define C_BARO_COMP_UART_DIAG 0
#endif

// 高度估计台架诊断：默认关闭，独立构建时置 1。
// 200 Hz 运行姿态、垂直加速度和两级互补滤波，只发送遥测，不进入飞控/电机。
#ifndef C_HEIGHT_EST_UART_DIAG
#define C_HEIGHT_EST_UART_DIAG 0
#endif

// 无桨电机振动高度诊断：0=关闭；1=在正常手动飞控入口内附加 α–β 遥测，
// 复用 FlightLoop 的 IMU/姿态/气压采样，同时保留解锁、混控和 FlightSafety。
#ifndef C_HEIGHT_EST_MOTOR_DIAG
#define C_HEIGHT_EST_MOTOR_DIAG 0
#endif

// Z 轴三路来源诊断：在电机诊断入口内只保留 raw/pre-LPF/post-LPF Z 统计，
// 编译掉 BZ、参考姿态、双路 AZ、横滚俯仰和 X/Y 遥测。
#ifndef C_HEIGHT_EST_Z_DIAG
#define C_HEIGHT_EST_Z_DIAG 0
#endif

// 气压采样率/控制时序诊断：正常手动飞控入口内旁听 BaroMeasure，
// 只输出统计，不改变混控和 FlightSafety。
#ifndef C_BARO_RATE_DIAG
#define C_BARO_RATE_DIAG 0
#endif

// 64 Hz 纯气压高度/垂速验证：正常手动飞控入口，只用温补压力生成 HB、
// 滤波高度和滤波垂速，UART 验证；暂不接定高闭环。
#ifndef C_BARO64_EST_DIAG
#define C_BARO64_EST_DIAG 0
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

#if C_HEIGHT_EST_MOTOR_DIAG \
	&& (!C_FLIGHT_CONTROL_EN || !C_FLIGHT_BARO_EN || C_HEIGHT_EST_UART_DIAG)
#error "C_HEIGHT_EST_MOTOR_DIAG 必须走正常飞控并启用 C_FLIGHT_BARO_EN，不能与停转台架入口同时开启"
#endif
#if C_HEIGHT_EST_Z_DIAG && !C_HEIGHT_EST_MOTOR_DIAG
#error "C_HEIGHT_EST_Z_DIAG 必须与 C_HEIGHT_EST_MOTOR_DIAG 同时开启"
#endif
#if C_BARO_RATE_DIAG && (!C_FLIGHT_CONTROL_EN || !C_FLIGHT_BARO_EN)
#error "C_BARO_RATE_DIAG 必须走正常手动飞控并启用飞控气压采样"
#endif
#if C_BARO64_EST_DIAG \
	&& (!C_FLIGHT_CONTROL_EN || !C_FLIGHT_BARO_EN || !C_BARO_RATE_DIAG \
		|| C_BARO_SAMPLE_HZ != 64 || C_BARO_OSR != 8)
#error "C_BARO64_EST_DIAG 只允许 64 Hz/OSR8 正常飞控气压诊断"
#endif

#endif /* FLIGHT_CONFIG_H */
