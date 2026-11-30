#ifndef K3_DIAG_H
#define K3_DIAG_H

#include <types.h>
#include "FlightConfig.h"
#include "AltHold.h"

#if C_TWO_STAGE_DIAG
#define K3_DIAG_RING 1u
#else
#define K3_DIAG_RING 8u
#endif

typedef struct {
	u32 tick;
	s16 h_mm;
	s16 vz_mm_s;
	s16 trim;
	s16 req_pwm;
} K3DiagEntry;

typedef struct {
	u32 magic;
	u16 mode;
	u16 exit_reason;
	u16 reject_reason;
	u16 alt_valid;
	s32 trim;
	s32 base_thr;
	s32 req_thr;
	s32 out_thr;
	u16 base_pwm;
	u16 req_pwm;
	u16 actual_pwm[4];
	s16 h_mm;
	s16 vz_mm_s;
	u16 stick_state;
	s32 target_vz_q16;
	s32 target_h_q16;
	u32 n;
	u32 sat_count;
	u32 enter_count;
	u32 exit_count;
	u32 selftest;
	u16 ring_head;
	u16 ring_count;
	K3DiagEntry ring[K3_DIAG_RING];
} K3Diag;

extern K3Diag g_k3_diag;

void K3Diag_Init(void);
void K3Diag_Actual(u16 p0, u16 p1, u16 p2, u16 p3);
void K3Diag_Update(u32 now, const AltHold *alt_hold,
				   s32 trim, s32 base_thr, s32 req_thr, s32 out_thr,
				   u16 base_pwm, u16 req_pwm,
				   s32 h_mm, s32 vz_mm_s, u8 alt_valid, u8 armed);

#endif
