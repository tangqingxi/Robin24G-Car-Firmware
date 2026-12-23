#ifndef MC_RATE_CONTROL_H
#define MC_RATE_CONTROL_H

#include <types.h>

/*
 * 机体角速度 PID 控制。
 *
 * 输入角速度为机体 FRD 三轴，轴序横滚、俯仰、偏航，单位 rad/s。
 * 输出三轴目标力矩，单位 N·m，与 ControlAllocator 的
 * 力矩接口一致。采样间隔取相邻两次有效 IMU 采样的实际时间差，
 * 正常约为 0.005 s。
 *
 * 每轴：
 *   角速度误差 = 期望角速度 − 实测角速度
 *   角速度误差积分 = 上次积分 + 角速度误差 × 采样间隔
 *   期望角加速度 = Kp × 角速度误差 + Ki × 积分
 *                  − Kd × 实测角速度变化率
 *   目标力矩 = 该轴转动惯量 × 期望角加速度
 *
 * Kp 单位 s⁻¹，Ki 单位 s⁻²，Kd 无量纲；转动惯量取自 model.h，
 * 单位 kg·m²。
 *
 * 未解锁、上游无效、没有新 IMU 样本、采样间隔为零或超过 50 ms
 * 更新窗口时，清除积分和微分历史并输出零力矩。切换模式也清历史。
 * 恢复首拍计算比例项，积分按许可更新，微分项为零。
 * 三轴全部成功后才统一提交状态和输出。
 *
 * 整数字段与物理量的关系：
 *   角速度除以 1024 得到 rad/s，整数 1024 表示 1.0 rad/s；
 *   角速度积分除以 1024 得到 rad；
 *   力矩除以 1048576 得到 N·m，整数 1049 约表示 0.001 N·m。
 */

typedef struct __attribute__((aligned(4))) {
	s32 i_q10[3];           // 角速度误差积分，单位 rad
	s32 i_rem[3];           // 积分累加余数，供下一拍继续累积
	s32 gyro_prev_q10[3];   // 上一有效实测角速度，单位 rad/s
	u8 have_prev;           // 1=已有微分历史
	u8 last_mode;           // 上一控制模式，用于切换时清历史
} McRateControlState;

typedef struct __attribute__((aligned(4))) {
	s32 tau_q20[3];         // 三轴目标力矩，单位 N·m
	u8 valid;
} McRateControlOutput;

void McRateControl_Init(McRateControlState *s);

/*
 * 每个控制拍调用一次。
 *   mode          当前飞行模式
 *   armed         1=已解锁
 *   integrate     仅电机已输出时允许积分，否则清空积分及余数
 *   omega_d_q10   机体三轴期望角速度，单位 rad/s
 *   omega_valid   1=姿态控制器本拍有效
 *   gyro_q10      同拍实测机体角速度，已映射到 FRD 并扣除零偏，单位 rad/s
 *   dt_ticks      本 IMU 样本与上一有效样本之间的实际 tick 数
 *   new_sample    1=本拍有新 IMU 样本
 *   out           三轴目标力矩；无效时清零并置 valid=0
 */
void McRateControl_Update(McRateControlState *s, u8 mode, u8 armed, u8 integrate,
						  const s32 omega_d_q10[3], u8 omega_valid,
						  const s32 gyro_q10[3], u32 dt_ticks,
						  u8 new_sample, McRateControlOutput *out);

#endif /* MC_RATE_CONTROL_H */
