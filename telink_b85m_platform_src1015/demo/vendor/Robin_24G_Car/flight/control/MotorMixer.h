#ifndef MOTOR_MIXER_H
#define MOTOR_MIXER_H

#include "model.h"

// 手动油门与十字(+)四电机混控常量。
// 杆量 307 ≈ 满舵；推力中位 190，向上最多 340、向下最少 60。
// 340 的上限故意低于 PWM 上限 400，给 roll/pitch/yaw 差动留余量。
#define MOTOR_STICK_MAX          307
#define MOTOR_THR_MID            190
#define MOTOR_THR_SPAN           140
#define MOTOR_THR_MIN            60
#define MOTOR_THR_MAX            340
// 混控输出的绝对上下限；45 是电机能持续运行的最小 PWM，0 由安全门直接写。
#define MOTOR_PWM_MIN_RUN        45
#define MOTOR_PWM_MAX            400
// 解锁判定：油门必须低于 -250，且 pitch/roll/yaw 杆都在 ±45 内。
#define MOTOR_ARM_THR_MAX        (-250)
#define MOTOR_ARM_STICK_MAX      45

// Q10 纠偏为 4096 时，roll、pitch、yaw 限幅前的差动分别为 180、150、120。
// roll/pitch 力臂来自 flight/model.h：0.040 m / 0.048 m。
// pitch 系数由 roll 系数按力臂比换算：2880 × 40 ÷ 48 = 2400。
// 下面的编译期检查保证模型参数改动不会无意改变现有混控口径。
#define MOTOR_ROLL_DIFF_GAIN_Q16   2880
#define MOTOR_PITCH_DIFF_GAIN_Q16 \
	((MOTOR_ROLL_DIFF_GAIN_Q16 * MODEL_ARM_ROLL_MM) / MODEL_ARM_PITCH_MM)
#define MOTOR_YAW_DIFF_GAIN_Q16    1920
#define MOTOR_DIFF_LIMIT           160

#if MOTOR_PITCH_DIFF_GAIN_Q16 != 2400
#error "roll/pitch 力臂比应保持 pitch 混控系数 2400"
#endif

typedef struct __attribute__((aligned(2))) {
	unsigned short front;
	unsigned short rear;
	unsigned short left;
	unsigned short right;
	unsigned char limited;       // 1=本拍发生统一缩放限幅
} MotorMixerOutput;

int MotorMixer_Thrust(int fb);
void MotorMixer_Mix(int thrust, int corr_roll, int corr_pitch,
					int corr_yaw, MotorMixerOutput *out);

#endif /* MOTOR_MIXER_H */
