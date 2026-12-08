#ifndef MOTOR_MIXER_H
#define MOTOR_MIXER_H

#include <types.h>
#include "model.h"

// 手动油门与十字(+)四电机分配常量。
// 杆量 307 ≈ 满舵；推力中位 190，向上最多 340、向下最少 60。
#define MOTOR_STICK_MAX          307
#define MOTOR_THR_MID            190
#define MOTOR_THR_SPAN           140
#define MOTOR_THR_MIN            60
#define MOTOR_THR_MAX            340
// 分配器输出的绝对上下限；45 是电机能持续运行的最小 PWM，0 由安全门直接写。
#define MOTOR_PWM_MIN_RUN        45
#define MOTOR_PWM_MAX            400
// 解锁判定：油门必须低于 -250，且 pitch/roll/yaw 杆都在 ±45 内。
#define MOTOR_ARM_THR_MAX        (-250)
#define MOTOR_ARM_STICK_MAX      45

// 单路推力边界，Q16 N；由 model.h 的推力系数和电机 PWM 边界派生。
#define MOTOR_THRUST_MIN_Q16 \
	((s32)(((long long)MODEL_K_PWM_Q30 * MOTOR_PWM_MIN_RUN * MOTOR_PWM_MIN_RUN \
			+ 8192LL) >> 14))
#define MOTOR_THRUST_MAX_Q16 \
	((s32)(((long long)MODEL_K_PWM_Q30 * MOTOR_PWM_MAX * MOTOR_PWM_MAX \
			+ 8192LL) >> 14))

typedef struct __attribute__((aligned(4))) {
	unsigned short front;
	unsigned short rear;
	unsigned short left;
	unsigned short right;
	unsigned short s_rp_q15;    // roll/pitch 保留比例，Q15
	unsigned short s_yaw_q15;   // yaw 保留比例，Q15
	unsigned char limited;      // 1=本拍发生饱和限权
	unsigned char segment;      // 0=全量，1=第一段，2=第二段
	s32 thrust_q16[4];          // 取整前四路推力，Q16 N，仅诊断用
} MotorMixerOutput;

int MotorMixer_Thrust(int fb);
/* 把目标力矩分配给四路电机。
 * base_pwm 为手动油门/K3 的基础 PWM；tau_q20 为 roll/pitch/yaw 目标力矩，
 * Q20 N·m；priority_q15 为饱和时的 roll/pitch 优先权重。 */
void MotorMixer_Allocate(int base_pwm, const s32 tau_q20[3], int priority_q15,
						 MotorMixerOutput *out);

#endif /* MOTOR_MIXER_H */
