#ifndef AZ_SAMPLE_H
#define AZ_SAMPLE_H

#include <types.h>
#include "UserEuler.h"

#define AZ_SAMPLE_RING 64u
#define AZ_SAMPLE_STABLE_TICKS (1u * 24000000u)
#define AZ_SAMPLE_WINDOW_TICKS (5u * 24000000u)
#define AZ_SAMPLE_TRIGGER_MM 2500

typedef struct {
	u32 tick;
	s16 raw_z;
	s16 pre_z;
	s16 post_z;
	s16 az_debias;
} AzSampleEntry;

typedef struct {
	u32 magic;
	u32 n;
	u16 base_min;
	u16 base_max;
	u16 actual_min;
	u16 actual_max;
	s32 sum[4];
	s16 min[4];
	s16 max[4];
	u16 ring_head;
	u16 ring_count;
	u16 trigger_pos;
	u16 ring_frozen;
	u32 trigger_tick;
	u32 valid_count;
	u32 sat_count;
	AzSampleEntry ring[AZ_SAMPLE_RING];
} AzSampleDiag;

extern AzSampleDiag g_az_sample;

void AzSample_Init(void);
void AzSample_Control(u32 now, u8 armed, s32 fb, u16 base_pwm,
					  u16 p0, u16 p1, u16 p2, u16 p3,
					  const s32 acc_pre[3], const s32 acc_post[3],
					  s32 raw_z, const s32 q[4],
					  u8 att_ready, u8 imu_valid, u8 still);

#endif
