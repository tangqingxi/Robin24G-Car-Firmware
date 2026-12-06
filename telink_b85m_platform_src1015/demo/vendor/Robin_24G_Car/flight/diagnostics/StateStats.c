#include "FlightConfig.h"
#if C_STATE_STATS
#include "StateStats.h"

StateStatsDiag g_state_stats;
static u16 s_ref[STATE_STATS_SLOTS];
static u32 s_last_hb[STATE_STATS_SLOTS];

static u16 minu(u16 a, u16 b) { return a < b ? a : b; }
static u16 maxu(u16 a, u16 b) { return a > b ? a : b; }

void StateStats_Init(void)
{
	u32 i;
	g_state_stats.magic = 0x53545331u; // "STS1"
	g_state_stats.max_ticks = 0;
	g_state_stats.remain_min_ticks = 0xFFFFFFFFu;
	g_state_stats.missed_ticks = 0;
	for (i = 0; i < STATE_STATS_SLOTS; i++) {
		g_state_stats.slot[i].n = 0;
		g_state_stats.slot[i].base_min = 0;
		g_state_stats.slot[i].base_max = 0;
		g_state_stats.slot[i].actual_min = 0;
		g_state_stats.slot[i].actual_max = 0;
		g_state_stats.slot[i].h_start_mm = 0;
		g_state_stats.slot[i].h_end_mm = 0;
		g_state_stats.slot[i].vz_sum_mm_s = 0;
		g_state_stats.slot[i].vz_min_mm_s = 0;
		g_state_stats.slot[i].vz_max_mm_s = 0;
		g_state_stats.slot[i].hb_count = 0;
		g_state_stats.slot[i].start_tick = 0;
		g_state_stats.slot[i].active = 0;
		g_state_stats.slot[i].done = 0;
		s_last_hb[i] = 0;
		s_ref[i] = 0;
	}
}

void StateStats_Update(u32 now, u8 armed, u16 base_pwm,
					   u16 p0, u16 p1, u16 p2, u16 p3,
					   s32 h_mm, s32 vz_mm_s, u32 hb_seq,
					   s32 hb_mm, s32 az_q16,
					   u32 max_ticks, u32 remain_min_ticks,
					   u32 missed_ticks, u8 ready)
{
	u16 amin = minu(minu(p0, p1), minu(p2, p3));
	u16 amax = maxu(maxu(p0, p1), maxu(p2, p3));
	u8 slot;
	u32 elapsed;
	StateStatsSlot *s;

	// 未就绪前 n 保持 0，稳定等待也不开始；未完成窗口直接作废。
	if (!ready) {
		for (u32 i = 0; i < STATE_STATS_SLOTS; i++) {
			if (!g_state_stats.slot[i].done) g_state_stats.slot[i].active = 0;
		}
		return;
	}
	if (!armed && amax == 0) slot = 0;
	else if (armed && base_pwm <= 120 && amax > 0) slot = 1;
	else if (armed && base_pwm >= 150 && amax > 0) slot = 2;
	else {
		for (u32 i = 0; i < STATE_STATS_SLOTS; i++) {
			if (!g_state_stats.slot[i].done) g_state_stats.slot[i].active = 0;
		}
		return;
	}
	s = &g_state_stats.slot[slot];
	if (s->done) return;

	// 固定参考 PWM 在进入档位时锁存，不跟随当前 base_min/max 漂移。
	if (!s->active) {
		s->active = 1;
		s->start_tick = now;
		s->n = 0;
		s->hb_count = 0;
		s_ref[slot] = base_pwm;
	}
	if (base_pwm + 5 < s_ref[slot] || base_pwm > s_ref[slot] + 5) {
		// 缓慢推杆累计超过 ±5 也重开，避免多档混在一起。
		s->active = 1;
		s->start_tick = now;
		s->n = 0;
		s->hb_count = 0;
		s_ref[slot] = base_pwm;
		return;
	}
	elapsed = (u32)(now - s->start_tick);
	if (elapsed < STATE_STATS_WAIT) return;
	if (elapsed >= STATE_STATS_WAIT + STATE_STATS_WIN) {
		s->done = 1;
		return;
	}
	if (s->n == 0) {
		// 稳满 1 秒后的第一条正式样本建立窗口基线。
		s->base_min = base_pwm;
		s->base_max = base_pwm;
		s->actual_min = amin;
		s->actual_max = amax;
		s->h_start_mm = h_mm;
		s->h_end_mm = h_mm;
		s->vz_sum_mm_s = 0;
		s->vz_min_mm_s = 0;
		s->vz_max_mm_s = 0;
		s->hb_start_mm = hb_mm;
		s->hb_end_mm = hb_mm;
		s->hb_min_mm = hb_mm;
		s->hb_max_mm = hb_mm;
		s->az_sum_mm_s = 0;
		s->az_min_mm_s = 0;
		s->az_max_mm_s = 0;
		s_last_hb[slot] = hb_seq;
	}
	s->base_min = minu(s->base_min, base_pwm);
	s->base_max = maxu(s->base_max, base_pwm);
	s->actual_min = minu(s->actual_min, amin);
	s->actual_max = maxu(s->actual_max, amax);
	s->h_end_mm = h_mm;
	s->vz_sum_mm_s += vz_mm_s;
	if (s->n == 0) {
		s->vz_min_mm_s = (s16)vz_mm_s;
		s->vz_max_mm_s = (s16)vz_mm_s;
	} else {
		if (vz_mm_s < s->vz_min_mm_s) s->vz_min_mm_s = (s16)vz_mm_s;
		if (vz_mm_s > s->vz_max_mm_s) s->vz_max_mm_s = (s16)vz_mm_s;
	}
	{
		s32 az_mm_s = (az_q16 * 1000) / 65536;
		s->az_sum_mm_s += az_mm_s;
		if (s->n == 0) {
			s->az_min_mm_s = (s16)az_mm_s;
			s->az_max_mm_s = (s16)az_mm_s;
		} else {
			if (az_mm_s < s->az_min_mm_s) s->az_min_mm_s = (s16)az_mm_s;
			if (az_mm_s > s->az_max_mm_s) s->az_max_mm_s = (s16)az_mm_s;
		}
	}
	s->hb_end_mm = hb_mm;
	if (hb_mm < s->hb_min_mm) s->hb_min_mm = hb_mm;
	if (hb_mm > s->hb_max_mm) s->hb_max_mm = hb_mm;
	if (hb_seq != s_last_hb[slot]) {
		s_last_hb[slot] = hb_seq;
		s->hb_count++;
	}
	s->n++;
	g_state_stats.max_ticks = max_ticks;
	if (remain_min_ticks < g_state_stats.remain_min_ticks)
		g_state_stats.remain_min_ticks = remain_min_ticks;
	g_state_stats.missed_ticks = missed_ticks;
}
#endif
