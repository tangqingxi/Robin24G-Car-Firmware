#include "FlightConfig.h"
#if C_AZ_SAMPLE_IMAGE
#include "AzSample.h"
#include "VerticalAccel.h"

AzSampleDiag g_az_sample;
static VerticalAccel s_vac;
static s32 s_bias_sum;
static u32 s_bias_n;
static u8 s_bias_ready;
static u8 s_window_active;
static u8 s_window_done;
static u16 s_base_ref;
static u32 s_window_start;
static s16 s_last_debias;
static u8 s_triggered;
static u8 s_trigger_wait;

static s16 clamp16(s32 v, u32 *sat)
{
	if (v > 32767) { if (sat) (*sat)++; return 32767; }
	if (v < -32768) { if (sat) (*sat)++; return -32768; }
	return (s16)v;
}
static u16 min4(u16 a, u16 b) { return a < b ? a : b; }
static u16 max4(u16 a, u16 b) { return a > b ? a : b; }

void AzSample_Init(void)
{
	u32 i;
	g_az_sample.magic = 0x415A5331u; // "AZS1"
	g_az_sample.n = 0;
	g_az_sample.base_min = 0;
	g_az_sample.base_max = 0;
	g_az_sample.actual_min = 0;
	g_az_sample.actual_max = 0;
	g_az_sample.ring_head = 0;
	g_az_sample.ring_count = 0;
	g_az_sample.trigger_pos = 0;
	g_az_sample.ring_frozen = 0;
	g_az_sample.trigger_tick = 0;
	g_az_sample.valid_count = 0;
	g_az_sample.sat_count = 0;
	for (i = 0; i < 4; i++) {
		g_az_sample.sum[i] = 0;
		g_az_sample.min[i] = 0;
		g_az_sample.max[i] = 0;
	}
	VerticalAccel_Init(&s_vac);
	s_bias_sum = 0;
	s_bias_n = 0;
	s_bias_ready = 0;
	s_window_active = 0;
	s_window_done = 0;
	s_base_ref = 0;
	s_window_start = 0;
	s_last_debias = 0;
	s_triggered = 0;
	s_trigger_wait = 0;
}

void AzSample_Control(u32 now, u8 armed, s32 fb, u16 base_pwm,
					  u16 p0, u16 p1, u16 p2, u16 p3,
					  const s32 acc_pre[3], const s32 acc_post[3],
					  s32 raw_z, const s32 q[4],
					  u8 att_ready, u8 imu_valid, u8 still)
{
	euler_q_t qq;
	s32 az_mm;
	u16 amin, amax;
	s16 raw_s, pre_s, post_s, az_s;
	u32 sat = 0;
	u32 elapsed;
	u8 in_window;

	if (!att_ready || !imu_valid) return;
	for (u32 qi = 0; qi < 4; qi++) qq.q[qi] = q[qi];
	// 此处复用垂直投影，但采样版不启用垂直融合滤波器。
	if (!VerticalAccel_Update(&s_vac, &qq, acc_post, now, now, 1, 1)) return;
	az_mm = s_vac.az_mm_s2;
	amin = min4(min4(p0, p1), min4(p2, p3));
	amax = max4(max4(p0, p1), max4(p2, p3));

	// 去偏只使用锁定、PWM 全零、静置判定通过的拍。
	if (!s_bias_ready) {
		if (!armed && amax == 0 && still) {
			s_bias_sum += az_mm;
			s_bias_n++;
			if (s_bias_n >= 1000u) {
				s_bias_sum /= (s32)s_bias_n;
				s_bias_ready = 1;
			}
		}
		return;
	}

	if (armed && base_pwm > 0 && amax > 0) {
		if (!s_window_active || base_pwm + 5 < s_base_ref
			|| base_pwm > s_base_ref + 5) {
			s_window_active = 1;
			s_window_done = 0;
			s_base_ref = base_pwm;
			s_window_start = now;
			g_az_sample.n = 0;
			g_az_sample.base_min = base_pwm;
			g_az_sample.base_max = base_pwm;
			g_az_sample.actual_min = amin;
			g_az_sample.actual_max = amax;
			for (u32 i = 0; i < 4; i++) {
				g_az_sample.sum[i] = 0;
				g_az_sample.min[i] = 0;
				g_az_sample.max[i] = 0;
			}
		}
		elapsed = (u32)(now - s_window_start);
		in_window = (elapsed >= AZ_SAMPLE_STABLE_TICKS
					 && elapsed < AZ_SAMPLE_STABLE_TICKS + AZ_SAMPLE_WINDOW_TICKS);
		if (!s_window_done && in_window) {
			raw_s = clamp16(raw_z, &g_az_sample.sat_count);
			pre_s = clamp16(acc_pre[2], &g_az_sample.sat_count);
			post_s = clamp16(acc_post[2], &g_az_sample.sat_count);
			az_s = clamp16(az_mm - s_bias_sum, &g_az_sample.sat_count);
			{
				s16 v[4] = { raw_s, pre_s, post_s, az_s };
				for (u32 i = 0; i < 4; i++) {
					if (g_az_sample.n == 0) {
						g_az_sample.min[i] = v[i];
						g_az_sample.max[i] = v[i];
					} else {
						if (v[i] < g_az_sample.min[i]) g_az_sample.min[i] = v[i];
						if (v[i] > g_az_sample.max[i]) g_az_sample.max[i] = v[i];
					}
					g_az_sample.sum[i] += v[i];
				}
			}
			g_az_sample.base_min = min4(g_az_sample.base_min, base_pwm);
			g_az_sample.base_max = max4(g_az_sample.base_max, base_pwm);
			g_az_sample.actual_min = min4(g_az_sample.actual_min, amin);
			g_az_sample.actual_max = max4(g_az_sample.actual_max, amax);
			g_az_sample.n++;
		}
		if (!s_window_done
			&& elapsed >= AZ_SAMPLE_STABLE_TICKS + AZ_SAMPLE_WINDOW_TICKS)
			s_window_done = 1;
	} else {
		in_window = 0;
	}

	if (g_az_sample.ring_frozen) return;
	{
		u16 h = g_az_sample.ring_head;
		s16 az_d;
		g_az_sample.ring[h].tick = now;
		g_az_sample.ring[h].raw_z = clamp16(raw_z, &g_az_sample.sat_count);
		g_az_sample.ring[h].pre_z = clamp16(acc_pre[2], &g_az_sample.sat_count);
		g_az_sample.ring[h].post_z = clamp16(acc_post[2], &g_az_sample.sat_count);
		az_d = clamp16(az_mm - s_bias_sum, &g_az_sample.sat_count);
		g_az_sample.ring[h].az_debias = az_d;
		g_az_sample.ring_head = (u16)((h + 1u) % AZ_SAMPLE_RING);
		if (g_az_sample.ring_count < AZ_SAMPLE_RING) g_az_sample.ring_count++;
		g_az_sample.valid_count++;
		{
			s32 diff = az_d - s_last_debias;
			s_last_debias = az_d;
			if (!s_triggered && in_window
				&& (diff < 0 ? -diff : diff) >= AZ_SAMPLE_TRIGGER_MM) {
				s_triggered = 1;
				s_trigger_wait = 32;
				g_az_sample.trigger_pos = h;
				g_az_sample.trigger_tick = now;
			} else if (s_triggered && s_trigger_wait) {
				s_trigger_wait--;
				if (s_trigger_wait == 0) g_az_sample.ring_frozen = 1;
			}
		}
	}
}
#endif
