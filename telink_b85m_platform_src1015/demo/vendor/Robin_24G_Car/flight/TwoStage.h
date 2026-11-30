#ifndef TWO_STAGE_H
#define TWO_STAGE_H

#include <types.h>

typedef struct {
	u32 magic;
	u32 tick;
	s32 h_q16;
	s32 vz_q16;
	s32 h_pred_q16;
	s32 vz_pred_q16;
	s32 pure_h_q16;
	s32 pure_vz_q16;
	s32 peak_vz_q16;
	u32 n;
	u32 over04;
	u32 hb_count;
	u32 late_hb;
	u32 gap_count;
	u32 expired_count;
	u32 duplicate;
	u32 valid;
	u32 hb_valid;
	u16 base_pwm;
	u16 motor_on;
} TwoStageDiag;

extern TwoStageDiag g_two_stage;

void TwoStage_Init(void);
void TwoStage_Az(s32 az_q16, u32 tick, u16 base_pwm, u8 motor_on);
void TwoStage_Hb(s32 hb_q16, u32 seq, u32 tick);
void TwoStage_Get(s32 *h_q16, s32 *vz_q16, u8 *valid);

#endif
