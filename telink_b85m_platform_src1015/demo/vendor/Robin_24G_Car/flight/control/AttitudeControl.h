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
	int yaw_deg100;       // 期望相对航向，0.01°，[-18000,18000]
	// 偏航积分的跨拍余数：半角 0.01° 和整角 0.01°，单位 1/2^20。
	// 小杆量每拍增量远小于 1 LSB，保留余数才能长时间对称累积。
	int yaw_half_rem;
	int yaw_deg_rem;
	int stick_last[2];    // 上一次横滚/俯仰杆量，用于“杆量没变不重算”
	int stick_yaw_last;   // 上一次偏航杆量
	unsigned char valid;          // 1=已收到过有效杆量
	unsigned char yaw_ref_valid;  // 1=期望航向参考已建立
} AttitudeControl;

void AttitudeControl_Init(AttitudeControl *ac);
void AttitudeControl_OnStick(AttitudeControl *ac, const int cmd[4]);
/* 四元数姿态外环 + 偏航前馈。
 * armed=1 且 total_thrust_q16>0 时按 dt_ticks 积分期望偏航；
 * 未解锁/零推力只保持当前航向，不追赶停机前的旧航向。 */
void AttitudeControl_Update(AttitudeControl *ac, const euler_q_t *att,
							unsigned char armed, s32 total_thrust_q16,
							u32 dt_ticks);
void AttitudeControl_ClearOutputs(AttitudeControl *ac);
void AttitudeControl_Inhibit(AttitudeControl *ac);

#endif /* ATTITUDE_CONTROL_H */
