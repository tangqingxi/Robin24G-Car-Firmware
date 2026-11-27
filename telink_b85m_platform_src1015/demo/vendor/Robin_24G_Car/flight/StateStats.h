#ifndef STATE_STATS_H
#define STATE_STATS_H

#include <types.h>

#define STATE_STATS_SLOTS 3u
#define STATE_STATS_WAIT (1u * 24000000u)
#define STATE_STATS_WIN  (5u * 24000000u)

typedef struct {
	u32 n;
	u16 base_min;
	u16 base_max;
	u16 actual_min;
	u16 actual_max;
	s32 h_start_mm;
	s32 h_end_mm;
	s32 hb_start_mm;
	s32 hb_end_mm;
	s32 hb_min_mm;
	s32 hb_max_mm;
	s32 vz_sum_mm_s;
	s16 vz_min_mm_s;
	s16 vz_max_mm_s;
	s32 az_sum_mm_s;
	s16 az_min_mm_s;
	s16 az_max_mm_s;
	u32 hb_count;
	u32 start_tick;
	u8 active;
	u8 done;
} StateStatsSlot;

typedef struct {
	u32 magic;
	u32 max_ticks;
	u32 remain_min_ticks;
	u32 missed_ticks;
	StateStatsSlot slot[STATE_STATS_SLOTS];
} StateStatsDiag;

extern StateStatsDiag g_state_stats;

void StateStats_Init(void);
void StateStats_Update(u32 now, u8 armed, u16 base_pwm,
					   u16 p0, u16 p1, u16 p2, u16 p3,
					   s32 h_mm, s32 vz_mm_s, u32 hb_seq,
					   s32 hb_mm, s32 az_q16,
					   u32 max_ticks, u32 remain_min_ticks,
					   u32 missed_ticks, u8 ready);

#endif
