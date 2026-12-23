#include "AttitudeEstimate.h"
#include "FlightConfig.h"

// 姿态估计调度层：负责把实际 IMU 采样间隔换算成积分步长，
// 维护上电静止初始化窗口，并在姿态未就绪或长间隔时阻止错误积分。
// 具体四元数积分和加速度纠偏在 UserEuler.c；静止/长间隔阈值来自 FlightTuning.h。

// 清空连续静止窗口：样本计数、三轴比力累加和累计时长都归零。
static void still_reset(AttitudeEstimate *a)
{
	a->still_ticks = 0;
	a->still_n = 0;
	a->still_sum[0] = 0;
	a->still_sum[1] = 0;
	a->still_sum[2] = 0;
}

// 上电初始化阶段：只有连续静止的样本才计入窗口。
// 窗口至少持续 FLIGHT_INIT_STILL_TICKS（24 MHz tick）且样本数大于 0 时，
// 用平均比力确定横滚/俯仰；任一拍不静止就清空窗口重新计时。
static void startup_step(AttitudeEstimate *a, const s32 acc_mg[3],
						 const s32 gyr_q10[3], u32 tick, u32 dt_ticks)
{
	u8 still = Euler_IsStill(acc_mg, gyr_q10, a->prev_acc,
							 a->still_prev_ok);
	int i;

	if (!still) {
		still_reset(a);
	} else {
		a->still_sum[0] += acc_mg[0];
		a->still_sum[1] += acc_mg[1];
		a->still_sum[2] += acc_mg[2];
		a->still_n++;
		a->still_ticks += dt_ticks;

		if (a->still_ticks >= FLIGHT_INIT_STILL_TICKS && a->still_n > 0) {
			s32 avg[3];

			// 除数显式转有符号，避免负的比力累加与无符号样本数相除时
			// 被提升成无符号运算。
			avg[0] = a->still_sum[0] / (s32)a->still_n;
			avg[1] = a->still_sum[1] / (s32)a->still_n;
			avg[2] = a->still_sum[2] / (s32)a->still_n;
			if (!Euler_InitFromAccel(&a->att, avg,
									 tick / FLIGHT_TICKS_PER_MS)) {
				still_reset(a);
			}
		}
	}
	for (i = 0; i < 3; i++) {
		a->prev_acc[i] = acc_mg[i];
	}
	a->still_prev_ok = 1;
}

void AttitudeEstimate_Init(AttitudeEstimate *a)
{
	AttitudeEstimate_Reset(a);
}

// 回到单位四元数并清空积分余数、静止窗口和上一拍比力；
// 上电、初始化失败或状态损坏时调用，复位后需要重新完成静止初始化。
void AttitudeEstimate_Reset(AttitudeEstimate *a)
{
	int i;

	Euler_Reset(&a->att);
	a->dt_rem = 0;
	a->still_prev_ok = 0;
	for (i = 0; i < 3; i++) {
		a->prev_acc[i] = 0;
	}
	still_reset(a);
}

u8 AttitudeEstimate_Update(AttitudeEstimate *a, const s32 acc_mg[3],
						   const s32 gyro_q10[3], u32 tick, u32 dt_ticks)
{
	u32 dt_100us = 0;

	// 间隔超过 100 ms：线性化积分误差过大，清积分端点、静止窗口，
	// 并把本拍积分时间置 0（本拍不推进姿态）。
	if (dt_ticks > (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US) {
		a->dt_rem = 0;
		a->att.have_prev = 0;
		still_reset(a);
		dt_ticks = 0;
	}
	// 把 24 MHz tick 换算成 100µs 积分步长；不足一步的 tick 留在 dt_rem，
	// 下一拍继续累计。这样 5 ms 控制拍不会因整数截断长期丢失时间。
	if (dt_ticks) {
		a->dt_rem += dt_ticks;
		dt_100us = a->dt_rem / FLIGHT_TICKS_PER_100US;
		a->dt_rem -= dt_100us * FLIGHT_TICKS_PER_100US;
	}

	// 初始化成功的那一拍只置 ready，不报告本拍更新成功。
	if (!a->att.ready) {
		startup_step(a, acc_mg, gyro_q10, tick, dt_ticks);
		return 0;
	}
	if (dt_100us > 0) {
		if (Euler_Update(&a->att, acc_mg, gyro_q10, (s32)dt_100us,
						 tick / FLIGHT_TICKS_PER_MS)) {
			return 1;
		}
	}
	return 0;
}

#if C_ATT_KP_BENCH
u8 AttitudeEstimate_UpdateKp(AttitudeEstimate *a, const s32 acc_mg[3],
							 const s32 gyro_q10[3], u32 tick, u32 dt_ticks,
							 att_i32 kp_q15)
{
	u32 dt_100us = 0;

	// 与正式 AttitudeEstimate_Update 相同的长间隔/静止初始化规则，
	// 只把四元数更新换成显式增益的 Euler_UpdateKp（台架 2.0/6.0/10.0）。
	if (dt_ticks > (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US) {
		a->dt_rem = 0;
		a->att.have_prev = 0;
		still_reset(a);
		dt_ticks = 0;
	}
	if (dt_ticks) {
		a->dt_rem += dt_ticks;
		dt_100us = a->dt_rem / FLIGHT_TICKS_PER_100US;
		a->dt_rem -= dt_100us * FLIGHT_TICKS_PER_100US;
	}
	if (!a->att.ready) {
		startup_step(a, acc_mg, gyro_q10, tick, dt_ticks);
		return 0;
	}
	if (dt_100us > 0) {
		if (Euler_UpdateKp(&a->att, acc_mg, gyro_q10, (s32)dt_100us,
						   tick / FLIGHT_TICKS_PER_MS, kp_q15)) {
			return 1;
		}
	}
	return 0;
}
#endif

u8 AttitudeEstimate_IsReady(const AttitudeEstimate *a)
{
	return a->att.ready;
}

const euler_q_t *AttitudeEstimate_GetState(const AttitudeEstimate *a)
{
	return &a->att;
}

u32 AttitudeEstimate_GetStillN(const AttitudeEstimate *a)
{
	return a->still_n;
}

u32 AttitudeEstimate_GetStillTicks(const AttitudeEstimate *a)
{
	return a->still_ticks;
}
