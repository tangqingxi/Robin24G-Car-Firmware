#ifndef AZ_DIAG_H
#define AZ_DIAG_H

#include <types.h>

#define AZ_DIAG_CHANNELS 9u
#define AZ_DIAG_SEGMENTS 3u
#define AZ_DIAG_SEG_TICKS (5u * 24000000u) // 每段约 5 秒

typedef struct {
	u32 n;
	s32 sum[AZ_DIAG_CHANNELS];
	s16 min[AZ_DIAG_CHANNELS];
	s16 max[AZ_DIAG_CHANNELS];
} AzDiagSeg;

typedef struct {
	u32 magic;
	u32 sample_ticks;
	AzDiagSeg seg[AZ_DIAG_SEGMENTS];
} AzDiag;

extern AzDiag g_az_diag;

void AzDiag_Init(void);
void AzDiag_Sample(u32 now, u8 armed, u8 estop_seen, u8 bias_ready,
				   s32 throttle, u8 pwm_on, const s32 acc_mg[3], const s32 q[4],
				   s32 az_mm_s2, s32 az_debias_mm_s2);

#endif
