#ifndef K3_HOLD_H
#define K3_HOLD_H

#include <types.h>

/*
 * 64 Hz 纯气压 K3 定高候选。
 *
 * 纯 P 候选（C_BARO64_K3_CAND）使用限幅高度 P；串级候选
 * （C_BARO64_K3_CASCADE）使用高度外环给目标垂速、垂速内环给推力修正。
 * 新版悬停候选（C_BARO64_K3_CASCADE_HOVER166）在中位死区内定高、
 * 死区外按杆量直接控垂速，两种模式共用垂速 PI 和积分状态。
 * 新版中位目标垂速由高度 P 直接生成，不再做 100/50 mm/s 限幅；
 * 历史锁存油门 P–PI 回退仍保留原限幅和限幅标志。
 * 第一次有效上升沿锁存切入总油门，首拍输出与切入前一致；中位时再锁存
 * 当拍估计高度。第二次按键或气压失效立即停止修正，并按每拍限速平滑
 * 交回手动。急停、失联、指令超时、姿态故障和上锁仍由 FlightSafety
 * 先行处理。
 */

#define K3_HOLD_OFF            0u
#define K3_HOLD_ACTIVE         1u
#define K3_HOLD_RETURN         2u

#define K3_HOLD_EXIT_NONE          0u
#define K3_HOLD_EXIT_DISARMED      1u
#define K3_HOLD_EXIT_BARO_INVALID  2u
#define K3_HOLD_EXIT_SECOND_KEY    4u
#define K3_HOLD_REJECT_NOT_ARMED   5u
#define K3_HOLD_REJECT_RC          6u
#define K3_HOLD_REJECT_ATT         7u
#define K3_HOLD_REJECT_BARO        8u

typedef struct __attribute__((aligned(4))) {
	u8 mode;
	u8 exit_reason;
	u8 reject_reason;
	u8 flags;              /* 诊断用：bit0 armed，bit1 遥控有效，bit2 姿态，bit3 气压 */
	s32 target_h_q16;      /* 中位锁存的目标高度，Q16 m，向上为正 */
	s32 base_throttle;     /* 切入时实际总油门，±307 */
	s32 trim;              /* 当前 PI 修正，叠加在切入总油门上 */
	s32 last_h_q16;
	s32 last_vz_q16;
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
	u8 reserved;
} K3Hold;

void K3Hold_Init(K3Hold *a);

/*
 * 每个控制拍调用一次。
 *   key_press         K3 短按上升沿，每个沿只置一次
 *   armed             当前已解锁
 *   rc_valid          链路与指令均有效
 *   att_ready         姿态估计已就绪
 *   baro_ok           气压零点已建立且样本未过期（调用方按当前控制拍判定）
 *   h_q16, vz_q16     当前滤波高度/垂速，向上为正
 *   manual_throttle   当前手动油门，±307
 * 返回本拍应送入混控的油门。
 */
s32 K3Hold_Update(K3Hold *a, u8 key_press, u8 armed, u8 rc_valid,
				  u8 att_ready, u8 baro_ok, s32 h_q16, s32 vz_q16,
				  s32 manual_throttle);

/* 控制与安全层写完后调用，保存四路实际 PWM 并按固定周期发送 K6 诊断帧。 */
void K3Hold_Service(K3Hold *a, u32 now, const u16 pwm[4]);

/* 串级候选的目标垂速，Q16 m/s，向上为正（控制器内部为 NED）；纯 P 返回 0。 */
s32 K3Hold_GetTargetVzUpQ16(const K3Hold *a);

/* 串级候选的垂速积分状态，Q16 m/s²，NED 方向；非串级候选返回 0。 */
s32 K3Hold_GetVzIntegralQ16(const K3Hold *a);

/* 串级候选的限幅状态：bit0 上升限幅，bit1 下降限幅，bit2 修正限幅，
 * bit3 变化率限制，bit4 输出限幅，bit5 积分抗饱和冻结，
 * bit6=1 表示新版 K3 处于离中杆量控垂速（0=中位定高）；
 * 悬停候选的 bit2 对应内部输出限幅，锁存油门版仍为 ±40；
 * 纯 P 候选始终返回 0。 */
u8 K3Hold_GetLimitFlags(const K3Hold *a);

#endif /* K3_HOLD_H */
