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
 * 把遥控杆量、姿态估计和垂向估计转换成后续控制器可读的给定。本模块只做
 * 给定映射，不执行位置/速度/姿态/角速度闭环，也不驱动电机。
 *
 * 坐标与方向：
 *   - 机体 FRD：X 向前、Y 向右、Z 向下；局部水平系 NED：N 向北、E 向东、D 向下；
 *   - 遥控杆量满行程为 ±307、中位为 0：右滚、前推、右偏航、上推油门为正；
 *   - 估计高度 h 和垂速 v_up 向上为正；进入本模块后统一换成 NED 的
 *     z = -h、v_D = -v_up，向下为正；
 *   - 水平加速度 a_N/a_E 以北/东为正；
 *   - 偏航角速度绕 NED 向下轴，正航向由北向东增加（从上方看为顺时针）。
 *
 * 整数字段与物理量的关系（在此集中说明，逐拍路径只读整数）：
 *   四元数分量除以 32768 为无量纲值，整数 32768 表示 1.0；
 *   推力除以 65536 得 N，整数 65536 表示 1 N；
 *   水平加速度除以 65536 得 m/s²；
 *   垂速除以 65536 得 m/s；
 *   高度参考除以 65536 得 m；
 *   偏航角速度除以 1024 得 rad/s，整数 1024 表示 1 rad/s；
 *   航向以 0.01° 为单位，18000 表示 180°。
 */

typedef struct __attribute__((aligned(4))) {
	u8 valid;             // 1=本拍遥控和姿态有效，模式给定可读
	u8 mode;              // FLIGHT_MODE_STABILIZED / FLIGHT_MODE_ALTITUDE
	u8 attitude_valid;    // 1=q_d、yaw_deg100、yaw_rate_d_q10 有效
	u8 yaw_lock_valid;    // 1=偏航杆已回中且航向已锁存
	u8 z_ref_valid;       // 1=Altitude 已锁高，z_ref 有效
	u8 vz_valid;          // 1=Altitude 垂速给定 vz_d 有效
	// 以下数值字段的定点格式固定，后续控制器按上面的换算直接解释。
	s32 q_d[4];           // Stabilized 期望姿态 [w,x,y,z]，机体系 FRD → NED
	s32 T_d_q16;          // Stabilized 总推力给定，沿机体向上，单位 N
	s32 yaw_deg100;       // 共用期望/锁存航向，0.01°，范围 ±180°
	s32 yaw_rate_d_q10;   // 绕 NED 向下轴的偏航角速度，单位 rad/s
	s32 a_n_d_q16;        // Altitude 北向加速度，单位 m/s²，北为正
	s32 a_e_d_q16;        // Altitude 东向加速度，单位 m/s²，东为正
	s32 vz_d_q16;         // Altitude NED 垂速给定，单位 m/s，向下为正
	s32 z_ref_q16;        // Altitude NED 高度参考，单位 m，z_ref=-h
} ManualSetpointOutput;

typedef struct __attribute__((aligned(4))) {
	u8 last_mode;         // 上一次模式，用于检测模式切换
	u8 yaw_ref_valid;     // 航向参考已建立
	u8 yaw_lock_valid;    // 回中后的航向已锁存
	u8 alt_hold_valid;    // Altitude 锁高有效
	u8 alt_entry_wait;    // K3 切入后等待首个有效垂向估计
	u8 alt_entry_protect; // 离中切入后，首次回中前保持切入时的锁高
	s32 yaw_deg100;       // 当前共用/锁存航向，0.01°
	s32 z_ref_q16;        // 锁存高度参考，NED，单位 m
	s32 alt_acc_q10;      // Altitude 满杆水平加速度上限，g·tan(最大倾角)，单位 m/s²
} ManualSetpointState;

void ManualSetpoint_Init(ManualSetpointState *s);

/*
 * 每个控制拍调用一次；控制频率 200 Hz，周期 5 ms。
 *   mode        当前 FlightLoop 模式
 *   cmd         RcInput 解码杆量：油门/偏航/俯仰/横滚，满行程 ±307
 *   rc_valid    链路与指令有效
 *   att         姿态估计结果；att_valid=1 时读取
 *   att_valid   本拍姿态估计有效
 *   h_q16       估计高度，向上为正，单位 m
 *   v_up_q16    估计垂速，向上为正，单位 m/s
 *   vert_valid  高度/垂速估计有效
 *   out         输出给定；任何输入失效时 valid=0，并清空相关锁存状态
 */
void ManualSetpoint_Update(ManualSetpointState *s, u8 mode,
						   const int cmd[4], u8 rc_valid,
						   const euler_q_t *att, u8 att_valid,
						   s32 h_q16, s32 v_up_q16, u8 vert_valid,
						   ManualSetpointOutput *out);

#endif /* MANUAL_SETPOINT_H */
