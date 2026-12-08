/*
 * RateTorque.c
 *
 * 角速度环的物理输出：目标角加速度 α，以及由主轴惯量换算的目标力矩 τ。
 *
 * 数据流（每拍、与姿态外环同一组角速度样本）：
 *   target_q10 − gyro_q10 = err_q10（Q10 rad/s）
 *   → α_q16 = Kp_q16 × err_q10 / 1024（Q16 rad/s²，纯 P）
 *   → τ_q20 = J_q20 × α_q16 / 65536（Q20 N·m，主轴解耦）
 *   → MotorMixer 推力分配 → 四路 PWM
 *
 * 定点位宽与舍入：
 *   - err×Kp 和 J×α 都可能超过 32 位，因此乘积统一用 long long；
 *     TC32 GCC 已有 long long 运行支持，工程内 BaroFixed.c 也使用该类型；
 *   - 右移前加半个 LSB，按远离零方向四舍五入；负数先取绝对值再还原符号，
 *     不依赖负数算术右移的实现细节；
 *   - τ 结果再做一次 s32 饱和，防止极端参数造成实现相关的整数回绕。
 *
 * 假设：
 *   - 只做角速度 P 环，不启用 I/D；
 *   - 惯量矩阵按主轴对角解耦，忽略惯量积；惯量来自 flight/model.h；
 *   - 模型估算惯量直接参与控制，tau_calibrated 只说明参数来源。
 */
#include "FlightConfig.h"
#include "model.h"
#include "RateTorque.h"

/* 有符号右移舍入：value / 2^shift，四舍五入且远离零。
 * shift 只取 10 或 16；value 已是 long long，避免 32 位中间量溢出。 */
static long long rt_round_shift(long long value, unsigned shift)
{
	long long half = 1LL << (shift - 1u);

	if (value >= 0) {
		return (value + half) >> shift;
	}
	return -(((-value) + half) >> shift);
}

/* 力矩结果饱和到 s32，保证写回结构体时不会发生实现相关的截断。 */
static s32 rt_sat_s32(long long v)
{
	if (v > 2147483647LL) {
		return 2147483647;
	}
	if (v < -2147483648LL) {
		return -2147483648LL;
	}
	return (s32)v;
}

/* 初始化：输出清零，记录惯量来源。 */
void RateTorque_Init(RateTorque *rt)
{
	int i;

	for (i = 0; i < 3; i++) {
		rt->alpha_cmd[i] = 0;
		rt->tau_cmd[i] = 0;
	}
	rt->tau_calibrated = MODEL_INERTIA_CALIBRATED ? 1u : 0u;
}

/* 每个有效控制拍调用一次：先算 α，再由主轴惯量算 τ。 */
void RateTorque_Update(RateTorque *rt, const int target_q10[3],
					   const int gyro_q10[3])
{
	int i;

	for (i = 0; i < 3; i++) {
		long long err = (long long)target_q10[i] - (long long)gyro_q10[i];
		long long kp;
		long long alpha;

		/* Kp 为 Q16 的 1/s；err 为 Q10 rad/s。
		 * α_Q16 = (err_Q10 / 1024) × (Kp_Q16 / 65536) × 65536
		 *       = err_Q10 × Kp_Q16 / 1024。 */
		if (i == 0) {
			kp = FLIGHT_ALPHA_KP_ROLL_Q16;
		} else if (i == 1) {
			kp = FLIGHT_ALPHA_KP_PITCH_Q16;
		} else {
			kp = FLIGHT_ALPHA_KP_YAW_Q16;
		}
		alpha = rt_round_shift(err * kp, 10u);
		rt->alpha_cmd[i] = (s32)alpha;
	}

	/* τ_Q20 = (J_Q20 / 2^20) × (α_Q16 / 2^16) × 2^20
	 *       = J_Q20 × α_Q16 / 2^16。 */
	rt->tau_cmd[0] = rt_sat_s32(rt_round_shift(
		(long long)MODEL_INERTIA_ROLL_Q20 * rt->alpha_cmd[0], 16u));
	rt->tau_cmd[1] = rt_sat_s32(rt_round_shift(
		(long long)MODEL_INERTIA_PITCH_Q20 * rt->alpha_cmd[1], 16u));
	rt->tau_cmd[2] = rt_sat_s32(rt_round_shift(
		(long long)MODEL_INERTIA_YAW_Q20 * rt->alpha_cmd[2], 16u));
}

/* 控制无效时只清输出；惯量来源标志属于配置状态，保留不动。 */
void RateTorque_ClearOutputs(RateTorque *rt)
{
	int i;

	for (i = 0; i < 3; i++) {
		rt->alpha_cmd[i] = 0;
		rt->tau_cmd[i] = 0;
	}
}
