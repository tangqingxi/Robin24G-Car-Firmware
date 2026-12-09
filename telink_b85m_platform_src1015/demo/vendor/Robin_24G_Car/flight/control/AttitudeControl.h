#ifndef ATTITUDE_CONTROL_H
#define ATTITUDE_CONTROL_H

#include <types.h>
#include "UserEuler.h"

// 外环状态；成员顺序保证 4 字节对齐，便于 TC32 整块访问。
typedef struct __attribute__((aligned(4))) {
	int tgt_att[2];       // 横滚/俯仰目标，0.01°，右滚/抬头为正
	int tgt_yaw_rate;     // 偏航目标角速度，Q10 rad/s，世界竖直轴
	int tgt_rate[3];      // 外环输出三轴目标角速度，Q10 rad/s，机体系
	int q_yaw[4];         // 期望偏航四元数，Q15
	int q_des[4];         // q_yaw ⊗ q_pitch ⊗ q_roll，Q15
	int q_err[4];         // inverse(q_est) ⊗ q_des，Q15
	int yaw_deg100;       // 当前用于构造 q_yaw 的航向，0.01°，
						  // [-18000,18000]；打杆=估计航向，回中=锁定航向
	int stick_last[2];    // 上一次横滚/俯仰杆量，用于“杆量没变不重算”
	int stick_yaw_last;   // 上一次偏航杆量
	unsigned char valid;          // 1=已收到过有效杆量
	unsigned char yaw_ref_valid;  // 1=偏航参考/航向状态已建立
	unsigned char yaw_lock_valid; // 1=偏航杆回中，固定航向已锁存
	unsigned char yaw_hold_pending; // 1=回中但零推力，待恢复推力后锁存
} AttitudeControl;

void AttitudeControl_Init(AttitudeControl *ac);
void AttitudeControl_OnStick(AttitudeControl *ac, const int cmd[4]);
/* 四元数姿态外环 + 偏航前馈。
 * 偏航杆非零时解除固定航向，每拍用估计偏航角构造 q_yaw；
 * 回中首个有效工作拍锁存估计航向，之后保持锁定值不追赶。
 * 零推力不建立新的回中锁定，恢复正推力后锁存恢复时的估计航向。
 * 未解锁/姿态无效/失联后重新建立参考时从当前估计航向开始。 */
void AttitudeControl_Update(AttitudeControl *ac, const euler_q_t *att,
							unsigned char armed, s32 total_thrust_q16,
							u32 dt_ticks);
void AttitudeControl_ClearOutputs(AttitudeControl *ac);
void AttitudeControl_Inhibit(AttitudeControl *ac);

#endif /* ATTITUDE_CONTROL_H */
