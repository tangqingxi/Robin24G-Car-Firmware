#ifndef ALTITUDE_MC_POS_CONTROL_H
#define ALTITUDE_MC_POS_CONTROL_H

#include <types.h>
#include "ManualSetpoint.h"

/*
 * Altitude 垂向 P–PID 控制器。
 *
 * 坐标：NED，向下为正。
 *   z      = -h      Q16 m
 *   v_D    = -v_up   Q16 m/s
 *   a_altz Q16 m/s²
 *
 * 输入：
 *   setpoint->z_ref_q16 / z_ref_valid   锁高参考，NED Q16 m
 *   setpoint->vz_d_q16 / vz_valid       离中垂速给定，NED Q16 m/s
 *   h_q16 / v_up_q16                    同拍气压估计，向上为正
 *   vert_valid                          同拍估计有效
 *   dt_ticks                            本拍实际控制间隔，系统 tick
 *
 * 输出：
 *   a_altz_d_q16  Q16 m/s²，NED 向下为正
 *   valid         1 表示本拍控制量和估计均有效
 *
 * 本模块输出目标垂速和垂向加速度给定，不解算姿态和总推力，不驱动电机。
 */

typedef struct __attribute__((aligned(4))) {
	s32 a_altz_d_q16;       // Q16 m/s²，NED 向下为正
	s32 vz_d_q16;           // 高度环或离中杆量给出的目标垂速，Q16 m/s，NED
	u8 valid;               // 1=本拍输出有效
} AltitudeMcPosControlOutput;

typedef struct __attribute__((aligned(4))) {
	s32 i_q16;              // 垂速积分状态，Q16 m/s²
	s32 i_rem;              // 积分跨拍余数，1 LSB = 2^-16/10000 m/s²
	s32 v_prev_q16;         // 上一拍实测 NED 垂速，Q16 m/s
	u8 have_prev;           // 1=已有微分历史
} AltitudeMcPosControlState;

void AltitudeMcPosControl_Init(AltitudeMcPosControlState *s);

/*
 * 每个 200 Hz 控制拍调用一次。
 *
 * 输入：
 *   s             控制器状态；Invalid 时清零积分 i_q16 和微分历史 v_prev。
 *   altitude_mode 1=Altitude 运行；0=Stabilized 或退出，输出无效并清状态。
 *   setpoint      ManualSetpoint 输出：
 *                   z_ref_q16/z_ref_valid：锁高参考，NED Q16 m；
 *                   vz_d_q16/vz_valid：离中目标垂速，NED Q16 m/s；
 *                   valid：给定总体有效。
 *   h_q16         同拍气压估计高度，向上为正；
 *   v_up_q16      同拍气压估计垂速，向上为正；
 *   vert_valid    1=同拍高度/垂速有效；
 *   dt_ticks      与上一有效控制的实际间隔，系统 tick。
 *
 * 运算：
 *   1) 边界转换：z=-h_q16，v_D=-v_up_q16；
 *   2) 目标垂速选择：z_ref_valid 时
 *        v_D,d = K_z × (z_ref - z)；
 *      否则 vz_valid 时 v_D,d = setpoint->vz_d_q16；
 *   3) e_v = v_D,d - v_D；
 *   4) P = K_vp × e_v；
 *   5) D = -K_vd × (v_D[k] - v_D[k-1]) / dt，
 *      首拍或恢复首拍只记录 v_D，D=0；
 *   6) I = I_prev + K_vi × e_v × dt；
 *   7) a_altz = P + I + D，直接写入输出，不做分量或输出限幅。
 *
 * 输出：
 *   a_altz_d_q16  Q16 m/s²，NED 向下为正；
 *   vz_d_q16      本拍目标垂速，Q16 m/s，NED；
 *   valid         1=本拍有效；0=模式不对、给定/估计失效或中间量溢出。
 *
 * 所有乘加用 32 位可表示性检查；任一步无法用 s32 表示时，
 * 清空积分和微分历史，输出零并置 valid=0，不回绕、不夹边界冒充结果。
 */
void AltitudeMcPosControl_Update(AltitudeMcPosControlState *s,
								 u8 altitude_mode,
								 const ManualSetpointOutput *setpoint,
								 s32 h_q16, s32 v_up_q16, u8 vert_valid,
								 u32 dt_ticks,
								 AltitudeMcPosControlOutput *out);

#endif /* ALTITUDE_MC_POS_CONTROL_H */
