#ifndef AUTO_ALT_H
#define AUTO_ALT_H

#include <types.h>

#define AUTO_ALT_DEADZONE 80
#define AUTO_ALT_VZ_MAX_Q16 65536
#define AUTO_ALT_LOCK_VZ_Q16 3277
#define AUTO_ALT_BRAKE_STEP_Q16 262
#define AUTO_ALT_HOVER_PWM 166

typedef struct {
	u32 magic;
	u16 state;
	u16 rearm;
	s32 target_vz_q16;
	s32 target_h_q16;
	s32 h_q16;
	s32 vz_q16;
	s32 manual;
	s32 out;
	s32 i_q16;
	u16 out_pwm;
	u16 actual_pwm[4];
	u32 lock_count;
	u32 invalid_count;
} AutoAltDiag;

extern AutoAltDiag g_auto_alt;

void AutoAlt_Init(void);
void AutoAlt_Update(u8 armed, u8 alt_valid, s32 h_q16, s32 vz_q16,
					s32 manual_throttle);
void AutoAlt_Actual(u16 p0, u16 p1, u16 p2, u16 p3);

#endif
