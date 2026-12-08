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
 *   - err×Kp 和 J×α 都超过 32 位；本文件用 16 位分段的有界 32 位乘法
 *     计算 (a×b)>>10/16，并对结果做 s32 饱和，不依赖 long long 和
 *     SDK 的 __muldi3；
 *   - 右移前加半个 LSB，按远离零方向四舍五入；负数先取绝对值再还原
 *     符号，不依赖负数算术右移的实现细节；
 *   - τ 结果饱和到 s32；MotorMixer 再做电机推力边界截断。
 *
 * 假设：
 *   - 只做角速度 P 环，不启用 I/D；
 *   - 惯量矩阵按主轴对角解耦，忽略惯量积；惯量来自 flight/model.h；
 *   - 模型估算惯量直接参与控制，tau_calibrated 只说明参数来源。
 */
#include "FlightConfig.h"
#include "model.h"
#include "RateTorque.h"

/*
 * 有界 32×32 → 64 位中间结果，再取 (a×b)>>shift，结果饱和到 s32。
 * b 必须非负（Kp 和惯量都是正数）；a 可正可负。
 *
 * 把 a、b 拆成 16 位高低段，四个 16×16 乘积都落在 32 位内；用 32 位
 * 加减和移位拼成 64 位乘积，避免 TC32 调用 __muldi3。
 * shift 只取 10 或 16。
 */
static s32 rt_mul_shift_s32(s32 a, s32 b, unsigned shift)
{
	u32 mag, alo, ahi, blo, bhi;
	u32 p0, p1, p2, p3, mid, lo, hi, res;
	u8 neg = (a < 0) ? 1u : 0u;

	if (a == 0 || b <= 0) {
		return 0;
	}
	// 取绝对值，INT32_MIN 也不会在 -a 处溢出。
	mag = neg ? ((u32)(-(a + 1)) + 1u) : (u32)a;
	alo = mag & 0xFFFFu;
	ahi = mag >> 16;
	blo = (u32)b & 0xFFFFu;
	bhi = (u32)b >> 16;

	p0 = alo * blo;
	p1 = ahi * blo;
	p2 = alo * bhi;
	p3 = ahi * bhi;

	// product = p0 + (p1+p2)<<16 + p3<<32。
	lo = p0;
	hi = 0;
	mid = p1 + p2;
	{
		u32 old = lo;

		lo += (mid << 16);
		if (lo < old) {
			hi++;
		}
	}
	hi += (mid >> 16);
	hi += p3;

	// 加半个 LSB 后右移，正负都用同一套幅值舍入。
	{
		u32 old = lo;

		lo += (1u << (shift - 1u));
		if (lo < old) {
			hi++;
		}
	}

	// 高 32 位还有有效位：结果超出 s32，饱和。
	if ((hi >> shift) != 0u) {
		return neg ? (-2147483647 - 1) : 2147483647;
	}
	res = (lo >> shift) | (hi << (32u - shift));
	if (!neg) {
		if (res > 0x7FFFFFFFu) {
			return 2147483647;
		}
		return (s32)res;
	}
	if (res >= 0x80000000u) {
		return (-2147483647 - 1);
	}
	return -(s32)res;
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
		s32 err = (s32)target_q10[i] - (s32)gyro_q10[i];
		s32 kp;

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
		rt->alpha_cmd[i] = rt_mul_shift_s32(err, kp, 10u);
	}

	/* τ_Q20 = (J_Q20 / 2^20) × (α_Q16 / 2^16) × 2^20
	 *       = J_Q20 × α_Q16 / 2^16。 */
	rt->tau_cmd[0] = rt_mul_shift_s32(rt->alpha_cmd[0],
									  MODEL_INERTIA_ROLL_Q20, 16u);
	rt->tau_cmd[1] = rt_mul_shift_s32(rt->alpha_cmd[1],
									  MODEL_INERTIA_PITCH_Q20, 16u);
	rt->tau_cmd[2] = rt_mul_shift_s32(rt->alpha_cmd[2],
									  MODEL_INERTIA_YAW_Q20, 16u);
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
