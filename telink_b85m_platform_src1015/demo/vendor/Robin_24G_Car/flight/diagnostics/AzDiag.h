#ifndef AZ_DIAG_H
#define AZ_DIAG_H

#include <types.h>

#define AZ_DIAG_CHANNELS 4u
#define AZ_DIAG_SEGMENTS 3u
#define AZ_DIAG_WAIT_TICKS (1u * 24000000u)
#define AZ_DIAG_SEG_TICKS (5u * 24000000u)

typedef struct {
	u32 n;
	s32 sum[AZ_DIAG_CHANNELS];
	s16 min[AZ_DIAG_CHANNELS];
	s16 max[AZ_DIAG_CHANNELS];
	u16 pwm_min;
	u16 pwm_max;
} AzDiagSeg;

typedef struct {
	u32 magic;
	u32 wait_ticks;
	u32 sample_ticks;
	AzDiagSeg seg[AZ_DIAG_SEGMENTS];
} AzDiag;

typedef struct {
	u32 now;
	s32 raw_z_lsb;
	s32 pre_lpf_z_mg;
	s32 post_lpf_z_mg;
	s32 az_mm_s2;
	s32 az_debias_mm_s2;
	u16 pwm_min;
	u16 pwm_max;
	u8 armed;
	u8 estop_seen;
	u8 bias_ready;
	u8 valid;
} AzDiagSample;

extern AzDiag g_az_diag;

void AzDiag_Init(void);
void AzDiag_Sample(const AzDiagSample *s);

#endif
