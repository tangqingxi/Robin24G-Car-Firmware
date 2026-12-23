#ifndef MOTOR_PWM_SETPOINT_H
#define MOTOR_PWM_SETPOINT_H

#include <types.h>
#include "ControlAllocator.h"
#include "MotorMixer.h"

/*
 * 四路目标推力 → 四路电机 PWM 占空比计数。
 *
 * 输入：
 *   控制分配结果，四路带符号目标推力，顺序为前、后、左、右，单位 N；
 *   同拍总推力 T_d，沿机体向上方向，单位 N。
 *
 * 输出沿用 MotorMixerOutput：
 *   front/rear/left/right：PWM 占空比计数，周期 400；
 *     200 表示 50%，400 表示 100%，45 是电机可连续运行的最小计数；
 *   limited=1 表示至少一路因负推力、低于最小运行值或超过上限被处理；
 *   thrust_q16[4] 保留分配器给出的原始目标推力，单位 N，供诊断。
 *
 * 单路电机模型：
 *   单路推力 = 电机推力系数 × PWM²
 *   PWM = sqrt(单路目标推力 / 电机推力系数)，取最近整数
 * 电机推力系数由 model.h 的 MODEL_K_PWM_Q30 给出。
 * 取最近整数时用相邻 PWM 的半整数分界判断，不先对平方值取整。
 *
 * 每路独立换算：
 *   目标推力为 0 → PWM 0；
 *   目标推力为负 → PWM 0，limited=1；
 *   正推力解算 PWM < 45 → PWM 45，limited=1；
 *   解算 PWM > 400 → PWM 400，limited=1；
 *   其余直接使用解算值。
 *
 * 总推力为 0 时四路 PWM 强制为 0，即使三轴力矩请求不为零。
 * 分配结果无效、电机模型非法或换算失败时四路清零。
 *
 * 整数换算：推力整数除以 65536 得到 N；PWM 是占空比计数。
 * 反解 PWM 时使用 PWM² = 推力整数 × 16384 / 电机推力系数。
 */

/*
 * 每个控制拍调用一次，返回 1 表示本拍换算成功。
 * alloc 无效、模型非法或内部溢出时返回 0，四路 PWM 清零。
 */
u8 MotorPwmSetpoint_Update(const ControlAllocatorOutput *alloc,
						   s32 total_q16, MotorMixerOutput *out);

/*
 * 单路目标推力 → PWM 计数，供共同推力反解等旧接口复用。
 * 输入单位 N；推力 ≤0 返回 0，正推力按最近整数换算并夹到
 * MOTOR_PWM_MIN_RUN..MOTOR_PWM_MAX。模型非法时返回 0。
 */
s32 MotorPwmSetpoint_ThrustToPwm(s32 thrust_q16);

#endif /* MOTOR_PWM_SETPOINT_H */
