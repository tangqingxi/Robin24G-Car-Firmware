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

// 悬停总推力 = mg，Q16 N；中位手动杆对应值。
#define MOTOR_HOVER_THRUST_Q16 ((s32)(((long long)MODEL_MASS_MG * MODEL_GRAVITY_Q16 + 500000LL) / 1000000LL))
// 单路 PWM 上限对应的四路总推力，Q16 N；最高手动杆对应值。
#define MOTOR_TOTAL_MAX_Q16  (4 * MOTOR_THRUST_MAX_Q16)

typedef struct __attribute__((aligned(4))) {
	unsigned short front;
	unsigned short rear;
	unsigned short left;
	unsigned short right;
	unsigned char limited;      // 1=至少一路被夹到电机推力边界
	s32 thrust_q16[4];          // 直接解算出的四路请求推力，Q16 N，诊断用
} MotorMixerOutput;

int MotorMixer_Thrust(int fb);
/* 手动油门 → 总推力 T，Q16 N；最低杆 0、中位 mg、最高杆四路 PWM 上限
 * 对应的总推力，以中位为节点分段线性。 */
s32 MotorMixer_ManualThrustQ16(int fb);
/* 单路实际 PWM → 推力估算，Q16 N；仅用于日志/诊断。 */
s32 MotorMixer_ThrustFromPwmQ16(int pwm);
/* 基础 PWM → 四路总推力，Q16 N；用于台架/旧接口换算。 */
s32 MotorMixer_TotalFromPwmQ16(int base_pwm);
/* 总推力 T → 单路共同 PWM 的理论反解，与 AllocateThrust 的共同推力
 * 路径一致：T≤0 返回 0，正值先按 T/4 开方，再夹到电机运行范围。 */
s32 MotorMixer_CommonPwmFromTotalQ16(s32 total_q16);
/* 总推力 T → 等效手动油门，Q8（1 LSB = 1/256 个杆量单位）。
 * 用于 K3 接管时把上一拍请求总推力还原成内部油门状态；反函数与
 * ManualThrustQ16 的中位分段一致。 */
s32 MotorMixer_ThrottleQ8FromTotalQ16(s32 total_q16);

/* 正式混控入口：总推力 T（Q16 N）和三轴目标力矩（Q20 N·m）。
 * 四路共同推力为 T/4；T≤0 时四路 PWM 直接写 0，忽略姿态力矩。 */
void MotorMixer_AllocateThrust(s32 total_q16, const s32 tau_q20[3],
							   MotorMixerOutput *out);

/* 旧基础 PWM 入口：先换算成等效总推力，再走正式入口。
 * 台架/历史测试使用；正式飞控使用 AllocateThrust。 */
void MotorMixer_Allocate(int base_pwm, const s32 tau_q20[3],
						 MotorMixerOutput *out);

#endif /* MOTOR_MIXER_H */
