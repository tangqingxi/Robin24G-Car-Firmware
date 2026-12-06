#ifndef BARO_MOTOR_DIAG_H
#define BARO_MOTOR_DIAG_H

#include <types.h>

/*
 * 64 Hz 气压计电机诊断（C_BARO64_MOTOR_DIAG）。
 *
 * 每个新的有效压力样本入队一帧 PM；控制拍末尾在 FlightSafety 之后
 * 取四路实际 PWM 发送。串口忙时保留一帧到下一控制拍重试；新样本到来
 * 前仍未发出则计丢帧。正常在样本被消费的同一控制拍发送，帧内同时
 * 给出 sample_tick、ctrl_tick 和 age_us，便于核对压力/PWM 对齐。
 *
 * pressure_01pa 为温补压力计数，单位 0.1 Pa；上位机显示时换算成 Pa。
 * est_flags 为 B6 状态位：bit0 零点已建立，bit1 有效，bit2 过期，
 * bit3 恢复；PM 帧 flags 的 bit4 表示当前已解锁。
 *
 * K3 短按沿只发送一条 MK 时间标记帧，不改变手动油门或混控。
 */
void BaroMotorDiag_Init(void);
void BaroMotorDiag_OnSample(u32 sample_tick, u32 seq, s32 pressure_01pa,
							s32 hb_mm, s32 h_mm, s32 vz_mm_s,
							u8 est_flags);
void BaroMotorDiag_OnKey(u32 now);
void BaroMotorDiag_Service(u32 now, const u16 pwm[4], u8 armed);

#endif /* BARO_MOTOR_DIAG_H */
