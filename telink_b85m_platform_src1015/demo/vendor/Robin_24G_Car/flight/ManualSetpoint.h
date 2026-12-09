#ifndef MANUAL_SETPOINT_H
#define MANUAL_SETPOINT_H

#include <types.h>
#include "UserEuler.h"

/* 飞行模式枚举；K3 模式状态机使用，给定模块按同一组值切换输出。 */
typedef enum {
	FLIGHT_MODE_STABILIZED = 0,
	FLIGHT_MODE_ALTITUDE = 1
} FlightMode;

/*
 * 手动给定模块。
 *
 * 本模块只把遥控杆量、姿态估计和垂向估计转换成后续控制器可读的给定，
 * 不执行任何位置/速度/姿态/角速度控制，也不驱动电机。
 *
 * 坐标与单位：
 * 坐标与单位：
 *   - cmd[0..3] 为 RcInput 解码的油门/偏航/俯仰/横滚，量纲为杆量单位
 *     ±307；右滚、前推、右偏航、上推油门为正；
 *   - 内部 Q15 杆量用 s32 保存，正满杆 32768 不能放进 s16；
 *     原始杆量先限到 ±307，再乘 32768 除以 307；
 *   - 高度 h、垂速 v_up 输入向上为正，Q16 m / Q16 m/s；
 *   - 模块内部垂向统一用 NED：z=-h，v_D=-v_up，向下为正；
 *   - q_d 为 Q15 四元数 [w,x,y,z]，机体系 FRD -> 水平系；
 *   - 总推力 T_d 为 Q16 N；
 *   - 水平加速度 a_N/a_E 为 Q16 m/s²，NED 北/东为正；
 *   - 偏航角速度为绕 NED 竖直轴的 Q10 rad/s。
 */

typedef struct __attribute__((aligned(4))) {
	u8 valid;             // 1=本拍遥控和姿态有效，模式给定可读
	u8 mode;              // FLIGHT_MODE_STABILIZED / FLIGHT_MODE_ALTITUDE
	u8 attitude_valid;    // 1=q_d、yaw_deg100、yaw_rate_d_q10 有效
	u8 yaw_lock_valid;    // 1=偏航杆回中且航向已锁存
	u8 z_ref_valid;       // 1=Altitude 已锁高，z_ref_q16 有效
	u8 vz_valid;          // 1=Altitude 垂速给定 vz_d_q16 有效
	// 以下数值字段的 Q 格式固定，后续控制器可直接按位解释。
	s32 q_d[4];           // Stabilized 期望姿态 [w,x,y,z]，Q15
	s32 T_d_q16;          // Stabilized 总推力给定，Q16 N
	s32 yaw_deg100;       // 共用期望/锁存航向，0.01°，[-18000,18000]
	s32 yaw_rate_d_q10;   // 世界竖直轴偏航角速度，Q10 rad/s
	s32 a_n_d_q16;        // Altitude 北向加速度，Q16 m/s²，北为正
	s32 a_e_d_q16;        // Altitude 东向加速度，Q16 m/s²，东为正
	s32 vz_d_q16;         // Altitude NED 垂速，Q16 m/s，向下为正
	s32 z_ref_q16;        // Altitude NED 高度参考，Q16 m，z_ref=-h
} ManualSetpointOutput;

typedef struct __attribute__((aligned(4))) {
	u8 last_mode;         // 上一次模式，用于检测模式切换
	u8 yaw_ref_valid;     // 航向参考已建立
	u8 yaw_lock_valid;    // 回中航向已锁存
	u8 alt_hold_valid;    // Altitude 锁高有效
	u8 alt_entry_wait;    // K3 切入后等待首个有效垂向估计
	u8 alt_entry_protect; // 离中切入后，首次回中前保持切入锁高
	s32 yaw_deg100;       // 当前共用航向/锁存航向，0.01°
	s32 z_ref_q16;        // 锁存高度，NED Q16 m
	s32 alt_acc_q10;      // Altitude 水平加速度上限 g·tan(倾角)，Q10
} ManualSetpointState;

void ManualSetpoint_Init(ManualSetpointState *s);

/*
 * 每个 200 Hz 控制拍调用一次。
 *   mode        当前 FlightLoop 模式
 *   cmd         RcInput 解码杆量：油门/偏航/俯仰/横滚，±307
 *   rc_valid    链路与指令有效
 *   att         姿态估计结果；att_valid=1 时读取
 *   att_valid   本拍姿态估计有效
 *   h_q16       估计高度，Q16 m，向上为正
 *   v_up_q16    估计垂速，Q16 m/s，向上为正
 *   vert_valid  高度/垂速估计有效
 *   out         输出给定；任何输入失效时 valid=0，并清空对应状态
 */
void ManualSetpoint_Update(ManualSetpointState *s, u8 mode,
						   const int cmd[4], u8 rc_valid,
						   const euler_q_t *att, u8 att_valid,
						   s32 h_q16, s32 v_up_q16, u8 vert_valid,
						   ManualSetpointOutput *out);

#endif /* MANUAL_SETPOINT_H */
