#ifndef ALT_HOLD_H
#define ALT_HOLD_H

#include <types.h>

// 定高模式与退出原因。
#define ALT_HOLD_OFF          0u
#define ALT_HOLD_ACTIVE       1u
#define ALT_HOLD_RETURN       2u

#define ALT_HOLD_EXIT_NONE        0u
#define ALT_HOLD_EXIT_DISARMED    1u
#define ALT_HOLD_EXIT_ALT_INVALID 2u
#define ALT_HOLD_EXIT_SECOND_KEY  4u
#define ALT_HOLD_REJECT_NOT_ARMED 5u
#define ALT_HOLD_REJECT_ATT       6u
#define ALT_HOLD_REJECT_ALT       7u
#define ALT_HOLD_REJECT_VZ        8u

#define ALT_HOLD_ENTER_VZ_Q16     26214   // 0.4 m/s
#define ALT_HOLD_TRIM_LIMIT       40      // 总推力修正上限约 18 PWM 计数
#define ALT_HOLD_TRIM_STEP        1       // 每拍约 0.46 PWM 计数
#define ALT_HOLD_TRIM_DIV         819     // 1 m 对应约 80 推力单位
#define ALT_HOLD_RETURN_STEP      4       // 交回手动时每拍最多约 1.8 PWM 计数

typedef struct __attribute__((aligned(4))) {
	u8 mode;
	u8 exit_reason;
	u8 reject_reason;
	u8 reserved;
	s32 target_h_q16;
	s32 base_throttle;
	s32 base_pwm;
	s32 target_vz_q16;
	s32 target_acc_q16;
	s32 stick_target_vz_q16;
	u8 stick_state;
	u8 height_locked;
	s32 trim;
	s32 last_h_q16;
	s32 last_vz_q16;
	s32 return_out;
	u32 key_count;
	u32 enter_count;
	u32 exit_count;
	u32 reject_count;
} AltHold;

void AltHold_Init(AltHold *a);
void AltHold_SetBasePwm(AltHold *a, s32 base_pwm);
s32 AltHold_Update(AltHold *a, u8 key_press, u8 armed, u8 att_ready,
				   u8 alt_valid, s32 h_q16, s32 vz_q16,
				   s32 manual_throttle);

#endif
