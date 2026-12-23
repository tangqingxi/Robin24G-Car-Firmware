#ifndef MOTOR_MIXER_H
#define MOTOR_MIXER_H

#include <types.h>
#include "model.h"

/*
 * 手动油门映射与四路 PWM 输出类型。
 *
 * 四个输出通道 front/rear/left/right 分别对应前、后、左、右电机；
 * PWM 为占空比计数，计数器周期 400（6 MHz PWM 时钟下约 66.7 µs、
 * 即 15 kHz），占空比 = PWM/400。
 *
 * 杆量为 RcInput 解码后的原始计数，满杆 ±307；油门中位对应 190 PWM。
 * 控制分配已迁移到 ControlAllocator，本文件保留手动油门到总推力的
 * 映射、总推力反解和 FlightSafety 使用的 MotorMixerOutput。
 */

// 手动油门与四路分配常量。杆量满量程 307 计数（≈满舵）；
// 油门中位 190 PWM 计数，公式按上下各 140 计数伸缩，最终夹到 60..340。
#define MOTOR_STICK_MAX          307
#define MOTOR_THR_MID            190
#define MOTOR_THR_SPAN           140
#define MOTOR_THR_MIN            60
#define MOTOR_THR_MAX            340
// 分配器输出的绝对上下限。45 是电机能持续运行的最小 PWM 计数，
// 0 由安全门直接写入；400 等于 PWM 计数器周期，即 100% 占空比。
#define MOTOR_PWM_MIN_RUN        45
#define MOTOR_PWM_MAX            400
// 解锁判定：油门必须低于 -250 计数，且 pitch/roll/yaw 杆都在 ±45 计数内。
#define MOTOR_ARM_THR_MAX        (-250)
#define MOTOR_ARM_STICK_MAX      45

// 单路推力上限，1 个计数 = 1/65536 N；由 k_pwm 和最大 PWM 计数
// 按 F = k_pwm × PWM² 派生，供控制分配判断是否可实现。
#define MOTOR_THRUST_MAX_Q16 \
	((s32)(((long long)MODEL_K_PWM_Q30 * MOTOR_PWM_MAX * MOTOR_PWM_MAX \
			+ 8192LL) >> 14))

// 悬停总推力 = m×g，1 个计数 = 1/65536 N；对应手动油门中位。
#define MOTOR_HOVER_THRUST_Q16 ((s32)(((long long)MODEL_MASS_MG * MODEL_GRAVITY_Q16 + 500000LL) / 1000000LL))
// 四路 PWM 上限对应的总推力，1 个计数 = 1/65536 N；对应最高手动杆。
#define MOTOR_TOTAL_MAX_Q16  (4 * MOTOR_THRUST_MAX_Q16)

typedef struct __attribute__((aligned(4))) {
	unsigned short front;       // 前电机 PWM 占空比计数
	unsigned short rear;        // 后电机 PWM 占空比计数
	unsigned short left;        // 左电机 PWM 占空比计数
	unsigned short right;       // 右电机 PWM 占空比计数
	unsigned char limited;      // 1=至少一路被夹到电机推力边界
	s32 thrust_q16[4];          // 夹限前四路请求推力，1 个计数 = 1/65536 N，诊断用
} MotorMixerOutput;

// 手动油门原始计数 fb（±307）→ 基础 PWM 计数（中位 190、±140）。
int MotorMixer_Thrust(int fb);
/* 手动油门 → 总推力 T，1 个计数 = 1/65536 N；最低杆 0、中位 m×g、
 * 最高杆四路 PWM 上限对应的总推力，以中位为节点分段线性。 */
s32 MotorMixer_ManualThrustQ16(int fb);
/* 总推力 T → 单路共同 PWM 计数的理论反解：T≤0 返回 0，
 * 正值先按 T/4 开方，再夹到电机运行范围。 */
s32 MotorMixer_CommonPwmFromTotalQ16(s32 total_q16);
/* 总推力 T → 等效手动油门，返回值以 1/256 个杆量计数为单位
 * （整数/256 = 杆量计数，例如 76800 表示 +300）。
 * 用于 K3 接管时把上一拍请求总推力还原成内部油门状态；反函数与
 * ManualThrustQ16 的中位分段一致。 */
s32 MotorMixer_ThrottleQ8FromTotalQ16(s32 total_q16);

#endif /* MOTOR_MIXER_H */
