#ifndef ALT_CURVE_LOG_H
#define ALT_CURVE_LOG_H

#include <types.h>

typedef struct {
	u32 magic;
	u32 attempts;
	u32 sent;
	u32 dropped;
	u32 last_tick;
	s32 last_h_mm;
	s32 last_hb_mm;
	s32 last_vz_mm_s;
	u32 last_seq;
	u16 last_pwm;
	u16 valid;
} AltCurveDiag;

extern AltCurveDiag g_alt_curve;

void AltCurve_Init(void);
// 25 Hz 非阻塞 ASCII 帧；发送忙时只丢弃本帧。
void AltCurve_Update(u32 tick, s32 h_q16, s32 hb_mm, s32 vz_q16,
					 u32 hb_seq, u8 valid, u16 actual_pwm);

#endif
