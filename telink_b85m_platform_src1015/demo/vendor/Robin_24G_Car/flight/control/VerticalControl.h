#ifndef VERTICAL_CONTROL_H
#define VERTICAL_CONTROL_H

#include <types.h>

/*
 * 垂向控制。
 *
 * 调用频率：200 Hz 控制拍，每个控制拍调用一次 Update。
 * 接管：K3 遥控短按上升沿触发；只在已解锁、遥控有效、姿态就绪且
 *       气压窗口有效时允许切入。
 * 模式：
 *   - 油门在中位死区内：锁存一次估计高度，位置环按 P×高度误差生成
 *     目标垂速，直接送入共用垂速环；不受杆量升降速度上限约束。
 *   - 油门离中：按杆量映射目标垂速，死区边缘为 0，满杆上升 0.50 m/s、
 *     下降 0.25 m/s。
 * 共用：垂速 PI、积分状态和推力修正；切换模式不重置积分。
 * 坐标：输入高度/垂速向上为正；控制器内部统一转 NED（向下为正），
 *       K6 输出前把目标垂速再转回向上为正。
 * 退出：第二次按键、气压失效、上锁或调用方判定失联时停止修正，
 *       按每拍限速平滑交回手动；急停/失联/姿态故障由 FlightSafety
 *       先行处理。
 */

#define VERTICAL_OFF            0u
#define VERTICAL_ACTIVE         1u
#define VERTICAL_RETURN         2u

#define VERTICAL_EXIT_NONE          0u
#define VERTICAL_EXIT_DISARMED      1u
#define VERTICAL_EXIT_BARO_INVALID  2u
#define VERTICAL_EXIT_SECOND_KEY    4u
#define VERTICAL_REJECT_NOT_ARMED   5u
#define VERTICAL_REJECT_RC          6u
#define VERTICAL_REJECT_ATT         7u
#define VERTICAL_REJECT_BARO        8u

/* 模式事件：每个事件只在发生拍置一次，由 FlightLoop 取走并送台架遥测。
 *   1=接管首拍，2=按键退出，3=气压失效退出，4=上锁退出。 */
#define VERTICAL_EVENT_NONE         0u
#define VERTICAL_EVENT_ENTRY        1u
#define VERTICAL_EVENT_KEY_EXIT     2u
#define VERTICAL_EVENT_BARO_EXIT    3u
#define VERTICAL_EVENT_DISARM_EXIT  4u

typedef struct __attribute__((aligned(4))) {
	u8 mode;
	u8 exit_reason;
	u8 reject_reason;
	u8 flags;              /* bit0 armed，bit1 遥控有效，bit2 姿态，bit3 气压 */
	s32 target_h_q16;      /* 中位锁存的目标高度，Q16 m，向上为正 */
	s32 base_throttle;     /* 切入时实际总油门，±307 */
	s32 trim;              /* 当前 PI 修正，叠加在切入总油门上 */
	s32 last_h_q16;        /* 本拍估计高度，Q16 m，向上为正 */
	s32 last_vz_q16;       /* 本拍估计垂速，Q16 m/s，向上为正 */
	s32 return_out;        /* 交回手动时的当前油门输出 */
	s32 req_throttle;      /* 本拍送给混控的油门请求 */
	u32 key_count;
	u32 enter_count;
	u32 exit_count;
	u32 reject_count;
	u32 emit_tick;
	u32 emit_seq;
	u16 pwm[4];            /* FlightSafety 写出后的四路实际 PWM */
	u8 pending;
	u8 event;              /* 本拍模式事件，取值 VERTICAL_EVENT_* */
} VerticalControl;

void VerticalControl_Init(VerticalControl *a);

/*
 * 每个 200 Hz 控制拍调用一次。
 *   key_press         K3 短按上升沿，每个沿只置一次
 *   armed             当前已解锁
 *   rc_valid          链路与指令均有效
 *   att_ready         姿态估计已就绪
 *   baro_ok           气压零点已建立、130 点窗口已满且样本未过期
 *   h_q16, vz_q16     当前估计高度/垂速，Q16 m、Q16 m/s，向上为正
 *   manual_throttle   当前手动油门，±307
 *   prev_total_q16    上一控制拍实际请求的总推力，Q16 N；接管首拍
 *                     继承它作为输出，当拍手动油门只用于目标垂速
 * 返回本拍应送入混控的油门。
 */
s32 VerticalControl_Update(VerticalControl *a, u8 key_press, u8 armed,
						   u8 rc_valid, u8 att_ready, u8 baro_ok,
						   s32 h_q16, s32 vz_q16, s32 manual_throttle,
						   s32 prev_total_q16);

/* 取走本拍模式事件；返回 VERTICAL_EVENT_NONE 表示没有事件。 */
u8 VerticalControl_TakeEvent(VerticalControl *a);

/* 控制与安全层写完后调用，保存四路实际 PWM 并按固定周期发送 K6 帧。 */
void VerticalControl_Service(VerticalControl *a, u32 now, const u16 pwm[4]);

/* 当前目标垂速，Q16 m/s，向上为正（控制器内部为 NED）。 */
s32 VerticalControl_GetTargetVzUpQ16(const VerticalControl *a);

/* 垂速积分状态，Q16 m/s²，NED 方向；测试用它核对积分方向和抗饱和。 */
s32 VerticalControl_GetVzIntegralQ16(const VerticalControl *a);

/* 限幅状态：bit2 修正限幅，bit3 变化率限制，bit4 输出限幅，
 * bit5 积分抗饱和冻结，bit6=1 表示离中杆量控垂速（0=中位定高）。 */
u8 VerticalControl_GetLimitFlags(const VerticalControl *a);

#endif /* VERTICAL_CONTROL_H */
