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

// 64 Hz 气压计电机诊断：在纯气压 B6 验证入口上，每个新的有效压力样本
// 追加一条 PM 帧，记录温补压力、样本 tick/序号和 FlightSafety 处理后的
// 四路实际 PWM。手动油门和姿态控制参与混控，K3 定高不参与。
// 独立构建时与 C_BARO64_EST_DIAG、C_BARO_RATE_DIAG 同时开启。
#ifndef C_BARO64_MOTOR_DIAG
#define C_BARO64_MOTOR_DIAG 0
#endif

// 64 Hz 气压低通 UART 诊断：复用 Baro64Est 的零点/未滤波 HB，
// 每个新压力样本同时更新 5/10/20 Hz 三个并联一阶低通，发 BHL 帧。
// 诊断输出只接 UART；正常手动飞控和 K3 估计器互不影响。
#ifndef C_BARO64_BHL_DIAG
#define C_BARO64_BHL_DIAG 0
#endif

// 200 Hz 高度低通诊断：压力仍 64 Hz，BHL 帧仍按压力样本发送；
// 5/10/20 Hz 三路滤波在 200 Hz 飞控循环里每 5 ms 用最近 HB 推进一步。
// 与 64 Hz BHL 诊断共用框/监视器，但独立构建、互斥。
#ifndef C_BARO64_BHL200_DIAG
#define C_BARO64_BHL200_DIAG 0
#endif

// 64 Hz 纯气压 K3 定高候选：正常飞控入口，复用 K3 按键上升沿和同一套
// 温补压力估计，高度低通 3000 ms、垂速 2000 ms；定高输出进入混控后
// 仍由 FlightSafety 处理。默认关闭，独立构建时用 -DC_BARO64_K3_CAND=1。
// 该版本是限幅高度 P 的纯 P 回退候选。
#ifndef C_BARO64_K3_CAND
#define C_BARO64_K3_CAND 0
#endif

// 64 Hz 纯气压 K3 P–PI 串级定高候选：共享上面的 K3 按键流程、气压估计
// 和滤波，控制律为高度—垂速串级，垂速内环 P=3、I=0.10 s^-2。
// 定高基础油门沿用切入时锁存的手动油门。独立构建时用
// -DC_BARO64_K3_CASCADE=1。
#ifndef C_BARO64_K3_CASCADE
#define C_BARO64_K3_CASCADE 0
#endif

// 64 Hz 纯气压 K3 悬停 166 串级候选：控制律和参数同 P–PI，但定高期间的
// 基础油门固定为 C_K3_HOLD_HOVER_PWM（默认 166），切入手动油门只用于
// 生成逐步归零的过渡偏置。独立构建时用
// -DC_BARO64_K3_CASCADE_HOVER166=1。
#ifndef C_BARO64_K3_CASCADE_HOVER166
#define C_BARO64_K3_CASCADE_HOVER166 0
#endif

// 两个串级候选共享的公共路径。
#define C_BARO64_K3_CASCADE_ANY \
	(C_BARO64_K3_CASCADE || C_BARO64_K3_CASCADE_HOVER166)
// 任一 K3 候选都需要的公共路径：估计器、按键沿和控制模块。
#define C_BARO64_K3_ANY \
	(C_BARO64_K3_CAND || C_BARO64_K3_CASCADE_ANY)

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
	&& (!C_FLIGHT_CONTROL_EN || !C_FLIGHT_BARO_EN \
		|| C_BARO_SAMPLE_HZ != 64 || C_BARO_OSR != 8)
#error "C_BARO64_EST_DIAG 只允许 64 Hz/OSR8 正常飞控气压诊断"
#endif
#if C_BARO64_MOTOR_DIAG \
	&& (!C_FLIGHT_CONTROL_EN || !C_FLIGHT_BARO_EN || !C_BARO_RATE_DIAG \
		|| !C_BARO64_EST_DIAG || C_BARO_SAMPLE_HZ != 64 || C_BARO_OSR != 8)
#error "C_BARO64_MOTOR_DIAG 只允许 64 Hz/OSR8 的 B6 + BR/BC 正常飞控诊断"
#endif
#if C_BARO64_MOTOR_DIAG \
	&& (C_BARO64_K3_ANY || C_AUTO_ALT || C_TWO_STAGE_K3 \
		|| C_HEIGHT_EST_MOTOR_DIAG \
		|| (defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG))
#error "电机气压诊断必须使用手动油门，不能与 K3/AutoAlt/其他电机诊断同开"
#endif
#if C_BARO64_BHL_DIAG \
	&& (!C_FLIGHT_CONTROL_EN || !C_FLIGHT_BARO_EN \
		|| !C_BARO64_EST_DIAG || C_BARO_SAMPLE_HZ != 64 || C_BARO_OSR != 8)
#error "BHL 气压低通诊断只允许 64 Hz/OSR8 的 B6 正常飞控诊断"
#endif
#if C_BARO64_BHL_DIAG \
	&& (C_BARO64_K3_ANY || C_AUTO_ALT || C_TWO_STAGE_K3 \
		|| C_BARO64_MOTOR_DIAG || C_HEIGHT_EST_MOTOR_DIAG \
		|| C_BARO64_BHL200_DIAG \
		|| (defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG))
#error "BHL 气压低通诊断必须使用手动油门，不能与 K3/AutoAlt/其他诊断同开"
#endif
#if C_BARO64_BHL200_DIAG \
	&& (!C_FLIGHT_CONTROL_EN || !C_FLIGHT_BARO_EN \
		|| !C_BARO64_EST_DIAG || C_BARO_SAMPLE_HZ != 64 || C_BARO_OSR != 8)
#error "200 Hz BHL 诊断只允许 64 Hz/OSR8 的 B6 正常飞控诊断"
#endif
#if C_BARO64_BHL200_DIAG \
	&& (C_BARO64_BHL_DIAG || C_BARO64_K3_ANY || C_AUTO_ALT \
		|| C_TWO_STAGE_K3 || C_BARO64_MOTOR_DIAG \
		|| C_HEIGHT_EST_MOTOR_DIAG \
		|| (defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG))
#error "200 Hz BHL 诊断必须使用手动油门，且不能与 64 Hz BHL/K3/AutoAlt/其他诊断同开"
#endif
#if C_BARO64_BHL200_DIAG \
	&& (C_BARO64_BHL200_VZ_HEIGHT_CH < 0 \
		|| C_BARO64_BHL200_VZ_HEIGHT_CH > 2)
#error "C_BARO64_BHL200_VZ_HEIGHT_CH 只能是 0(5Hz)/1(10Hz)/2(20Hz)"
#endif

// K3 候选只走正常飞控入口和 64 Hz 温补气压；与旧 K3、AutoAlt、VF 诊断
// 以及纯气压诊断镜像互斥，保证每条路径独立可回归。
#if C_BARO64_K3_ANY \
	&& (!C_FLIGHT_CONTROL_EN || !C_FLIGHT_BARO_EN \
		|| C_BARO_SAMPLE_HZ != 64 || C_BARO_OSR != 8)
#error "K3 候选只允许 64 Hz/OSR8 正常飞控气压路径"
#endif
#if C_BARO64_K3_ANY \
	&& (C_AUTO_ALT || C_TWO_STAGE_K3 || C_BARO64_EST_DIAG \
		|| (defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG))
#error "K3 候选不能与 AutoAlt、旧 K3、VF 诊断或纯气压诊断镜像同时开启"
#endif
#if (C_BARO64_K3_CAND + C_BARO64_K3_CASCADE \
	 + C_BARO64_K3_CASCADE_HOVER166) > 1
#error "K3 纯 P、锁存油门 P–PI 和悬停 166 候选只能三选一"
#endif

#endif /* FLIGHT_CONFIG_H */
