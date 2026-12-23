#ifndef FLIGHT_SAFETY_H
#define FLIGHT_SAFETY_H

#include "MotorMixer.h"
#include "FlightConfig.h"

// 遥控按键事件位（按键值按位给出）：0001=急停，0002=解锁，0004=K3 短按。
// 每个事件只在 0→1 上升沿处理一次，长按或重复射频包不会重复触发。
#define FLIGHT_EVENT_ESTOP        0x0001
#define FLIGHT_EVENT_UNLOCK       0x0002
#define FLIGHT_EVENT_DEMO         0x0004

// 解锁条件（FlightSafety_OnKey）：
//   本包有效、按键出现 0002 上升沿、同包无 0001 急停、油门杆低于 -250、
//   偏航/俯仰/横滚三轴都在 ±45 杆量内、姿态估计已就绪、遥控链路有效。
//
// 安全顺序：上电先进入 BOOT 锁定；急停、失联（500 ms）、指令超时（200 ms）
// 或姿态停更时，FlightSafety_Lock 立即清 armed 并写四路 0 PWM。该锁定发生在
// 采样和控制之前，之后即使控制链算出力矩，Apply 在上锁状态也强制写 0。
// 解锁只改变 armed，不直接写 PWM，四路仍由控制链和安全门共同决定。

// 锁定原因（历史遥测帧的 x 字段曾使用；本版仅作内部状态和诊断）
#define FLIGHT_LOCK_NONE          0   // 未锁定（已解锁）
#define FLIGHT_LOCK_BOOT          1   // 上电或姿态尚未就绪
#define FLIGHT_LOCK_LINK          2   // 遥控链路失联
#define FLIGHT_LOCK_CMD           3   // 有效摇杆数据超时
#define FLIGHT_LOCK_ATT           4   // 姿态更新中断
#define FLIGHT_LOCK_MANUAL        5   // 按键急停

typedef struct __attribute__((aligned(4))) {
	unsigned char armed;          // 1=已解锁，允许 Apply 输出混控结果
	unsigned char reason;         // 最近一次锁定原因，见 FLIGHT_LOCK_*
	unsigned short key_prev;      // 上一包按键值，用于检测 0→1 上升沿
	unsigned char att_ever_ready; // 1=姿态曾经就绪，用于区分 BOOT 与姿态故障
	unsigned char pwm_ready;      // 1=PWM 已初始化，Lock/Apply 可安全写四路
	unsigned char demo_key;       // 1=已记录一次待取走的 K3 短按事件
} FlightSafety;

void FlightSafety_Init(FlightSafety *s);
void FlightSafety_InitPwm(FlightSafety *s);
void FlightSafety_Lock(FlightSafety *s, unsigned char reason);
unsigned char FlightSafety_OnKey(FlightSafety *s, unsigned short key,
								 unsigned char packet_valid,
								 unsigned char thr_low,
								 unsigned char sticks_center,
								 unsigned char att_ready,
								 unsigned char link_ok);
void FlightSafety_NoteAttitude(FlightSafety *s);
void FlightSafety_UpdateFaults(FlightSafety *s, unsigned char link_ok,
							   unsigned char cmd_ok,
							   unsigned char att_updated);
void FlightSafety_Apply(FlightSafety *s, const MotorMixerOutput *out);
void FlightSafety_GetPwm(const FlightSafety *s, unsigned short out[4]);
/* 取走一次 K3 短按事件；每个按键沿只返回一次，重复射频包不会重复触发。 */
unsigned char FlightSafety_TakeDemoKey(FlightSafety *s);

#endif /* FLIGHT_SAFETY_H */
