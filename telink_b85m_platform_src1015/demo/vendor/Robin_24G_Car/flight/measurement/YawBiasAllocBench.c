/*
 * YawBiasAllocBench.c
 *
 * 联合台架诊断：
 *   1. 偏航陀螺零偏测量：四路等 PWM 档位，记录 Z 轴原始/校正陀螺和 yaw 目标；
 *   2. 持续饱和性能测量：正常控制路径下统计分配器和整拍耗时、饱和段和丢帧。
 *
 * 只在 C_YAW_BIAS_ALLOC_BENCH=1 的诊断构建里编译。正式基线为 0，不包含本
 * 模块的任何运行时代码。
 *
 * 诊断帧（10 Hz，非阻塞）：
 *   YBS,tick,seq,mode,phase,stable,setpoint,p0,p1,p2,p3,
 *       gz_raw,gz_q10,ytgt,temp_valid,temp
 *   YBA,tick,seq,mode,phase,lim,srp,syaw,seg,win,
 *       amean,amax,tmean,tmax,uamax,samax,utmax,stmax,
 *       sat,satrun,s1,s2,udrop,miss
 * 时间单位 µs，PWM 为实际输出，陀螺为原始 LSB 和 Q10 rad/s。
 */
#include "FlightConfig.h"

#if C_YAW_BIAS_ALLOC_BENCH

#include "YawBiasAllocBench.h"

extern volatile unsigned char uart_send_end;
u8 UartTrySend(unsigned char *dat, unsigned char len);
#ifndef FLIGHT_HOST_TEST
unsigned char *UartIdleTxBuffer(void);
#else
static char s_frame[128];
#endif

#define YB_FRAME_MAX 128

static u8 s_mode;
static u8 s_phase;
static u8 s_armed;
static u8 s_armed_prev;
static u8 s_stable;
static u16 s_key_prev;
static u32 s_step_start;

static u16 s_setpoint;
static u16 s_actual_pwm[4];
static s16 s_yaw_tgt_q10;
static s16 s_gz_raw;
static s32 s_gz_q10;

static u8 s_limited;
static u16 s_srp_q15;
static u16 s_syaw_q15;
static u8 s_segment;

static u32 s_tick_start;
static u32 s_alloc_start;
static u8 s_have_tick_start;
static u8 s_have_alloc_start;

static u8 s_win_ticks;
static u8 s_win_alloc_n;
static u32 s_win_alloc_sum;
static u16 s_win_alloc_max;
static u8 s_win_tick_n;
static u32 s_win_tick_sum;
static u16 s_win_tick_max;

static u16 s_unsat_alloc_max;
static u16 s_sat_alloc_max;
static u16 s_unsat_tick_max;
static u16 s_sat_tick_max;
static u32 s_sat_ticks;
static u16 s_sat_run;
static u16 s_sat_max_run;
static u32 s_seg1_ticks;
static u32 s_seg2_ticks;
static u16 s_uart_drop;
static u32 s_missed_total;
static u16 s_last_missed;
static u16 s_seq;

static char *yb_put_str(char *p, const char *s)
{
	while (*s) {
		*p++ = *s++;
	}
	return p;
}

static char *yb_put_u32(char *p, u32 v)
{
	char tmp[10];
	u8 n = 0;

	if (!v) {
		*p++ = '0';
		return p;
	}
	while (v && n < sizeof(tmp)) {
		tmp[n++] = (char)('0' + v % 10u);
		v /= 10u;
	}
	while (n) {
		*p++ = tmp[--n];
	}
	return p;
}

static char *yb_put_u32_lim(char *p, u32 v, u8 digits)
{
	u32 lim = 1;
	u8 i;

	for (i = 0; i < digits; i++) {
		lim *= 10u;
	}
	lim--;
	if (v > lim) {
		v = lim;
	}
	return yb_put_u32(p, v);
}

static char *yb_put_s32_lim(char *p, s32 v, u8 digits)
{
	if (v < 0) {
		*p++ = '-';
		return yb_put_u32_lim(p, (u32)(-(v + 1)) + 1u, digits);
	}
	return yb_put_u32_lim(p, (u32)v, digits);
}

static char *yb_put_hex32(char *p, u32 v)
{
	static const char hex[] = "0123456789ABCDEF";
	s8 i;

	for (i = 7; i >= 0; i--) {
		*p++ = hex[(v >> (i * 4)) & 0x0Fu];
	}
	return p;
}

static u32 yb_ticks_to_us(u32 ticks)
{
	u32 per_us = CLOCK_SYS_CLOCK_HZ / 1000000u;

	if (per_us == 0) {
		return 0;
	}
	return (ticks + per_us / 2u) / per_us;
}

/* 计时最大量按 u16 保存；超过 65535 µs 时封顶。 */
static u16 yb_us16(u32 us)
{
	return us > 65535u ? 65535u : (u16)us;
}

static u16 yb_phase_setpoint(u8 phase)
{
	if (phase == 1 || phase == 5) {
		return (u16)YB_YAW_PWM_LOW;
	}
	if (phase == 3) {
		return (u16)YB_YAW_PWM_HIGH;
	}
	return 0;
}

static void yb_reset_window(void)
{
	s_win_ticks = 0;
	s_win_alloc_n = 0;
	s_win_alloc_sum = 0;
	s_win_alloc_max = 0;
	s_win_tick_n = 0;
	s_win_tick_sum = 0;
	s_win_tick_max = 0;
}

static void yb_reset_stats(void)
{
	yb_reset_window();
	s_unsat_alloc_max = 0;
	s_sat_alloc_max = 0;
	s_unsat_tick_max = 0;
	s_sat_tick_max = 0;
	s_sat_ticks = 0;
	s_sat_run = 0;
	s_sat_max_run = 0;
	s_seg1_ticks = 0;
	s_seg2_ticks = 0;
	s_missed_total = 0;
	s_last_missed = 0;
	s_limited = 0;
	s_srp_q15 = 0;
	s_syaw_q15 = 0;
	s_segment = 0;
}

static u8 yb_send_frame(u32 now, char *frame)
{
	char *p = frame;
	u32 n;
	u32 alloc_mean = 0;
	u32 tick_mean = 0;

	if (s_mode == YB_MODE_YAW_BIAS) {
		p = yb_put_str(p, "YBS,");
		p = yb_put_hex32(p, now);
		*p++ = ',';
		p = yb_put_u32(p, s_seq);
		*p++ = ',';
		p = yb_put_u32(p, s_mode);
		*p++ = ',';
		p = yb_put_u32(p, s_phase);
		*p++ = ',';
		p = yb_put_u32(p, s_stable);
		*p++ = ',';
		p = yb_put_u32(p, s_setpoint);
		for (n = 0; n < 4; n++) {
			*p++ = ',';
			p = yb_put_u32(p, s_actual_pwm[n]);
		}
		*p++ = ',';
		p = yb_put_s32_lim(p, s_gz_raw, 6);
		*p++ = ',';
		p = yb_put_s32_lim(p, s_gz_q10, 6);
		*p++ = ',';
		p = yb_put_s32_lim(p, s_yaw_tgt_q10, 6);
		// 当前 IMU 没有可直接读取的温度，temp_valid=0，温度字段留空。
		*p++ = ',';
		p = yb_put_u32(p, 0);
		*p++ = ',';
		*p++ = '-';
	} else if (s_mode == YB_MODE_SAT_PERF) {
		if (s_win_alloc_n) {
			alloc_mean = s_win_alloc_sum / s_win_alloc_n;
		}
		if (s_win_tick_n) {
			tick_mean = s_win_tick_sum / s_win_tick_n;
		}
		p = yb_put_str(p, "YBA,");
		p = yb_put_hex32(p, now);
		*p++ = ',';
		p = yb_put_u32(p, s_seq);
		*p++ = ',';
		p = yb_put_u32(p, s_mode);
		*p++ = ',';
		p = yb_put_u32(p, s_phase);
		*p++ = ',';
		p = yb_put_u32(p, s_limited);
		*p++ = ',';
		p = yb_put_u32(p, s_srp_q15);
		*p++ = ',';
		p = yb_put_u32(p, s_syaw_q15);
		*p++ = ',';
		p = yb_put_u32(p, s_segment);
		*p++ = ',';
		p = yb_put_u32(p, s_win_ticks);
		*p++ = ',';
		p = yb_put_u32_lim(p, alloc_mean, 4);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_win_alloc_max, 4);
		*p++ = ',';
		p = yb_put_u32_lim(p, tick_mean, 4);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_win_tick_max, 4);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_unsat_alloc_max, 4);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_sat_alloc_max, 4);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_unsat_tick_max, 4);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_sat_tick_max, 4);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_sat_ticks, 6);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_sat_max_run, 4);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_seg1_ticks, 6);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_seg2_ticks, 6);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_uart_drop, 6);
		*p++ = ',';
		p = yb_put_u32_lim(p, s_missed_total, 6);
	} else {
		return 1;
	}
	*p++ = '\n';
	n = (u32)(p - frame);
	if (n > YB_FRAME_MAX) {
		s_uart_drop++;
		return 0;
	}
	if (!UartTrySend((unsigned char *)frame, (unsigned char)n)) {
		s_uart_drop++;
		return 0;
	}
	s_seq++;
	return 1;
}

void YawBiasAllocBench_Init(u32 now)
{
	s_mode = YB_MODE_OFF;
	s_phase = 0;
	s_armed = 0;
	s_armed_prev = 0;
	s_stable = 0;
	s_key_prev = 0;
	s_step_start = now;
	s_setpoint = 0;
	s_yaw_tgt_q10 = 0;
	s_gz_raw = 0;
	s_gz_q10 = 0;
	s_tick_start = now;
	s_alloc_start = now;
	s_have_tick_start = 0;
	s_have_alloc_start = 0;
	s_uart_drop = 0;
	s_seq = 0;
	s_last_missed = 0;
	yb_reset_stats();
}

u8 YawBiasAllocBench_OnKey(u16 key, u8 armed, u32 now)
{
	u8 new_key = (key & YB_ENTRY_KEY) && !(s_key_prev & YB_ENTRY_KEY);

	s_key_prev = key;
	if (!new_key) {
		return 0;
	}
	// 模式切换只允许在上锁时进行；解锁状态下忽略。
	if (armed) {
		return 1;
	}
	s_mode = (u8)((s_mode + 1u) % 3u);
	s_phase = 0;
	s_step_start = now;
	s_stable = 0;
	s_armed_prev = 0;
	s_setpoint = 0;
	yb_reset_stats();
	return 1;
}

void YawBiasAllocBench_Service(u32 now, u8 armed)
{
	u32 dur_ms;
	u32 elapsed_ms;

	s_armed = armed;
	if (s_mode == YB_MODE_YAW_BIAS) {
		if (!armed) {
			s_phase = 0;
			s_step_start = now;
			s_stable = 0;
			s_armed_prev = 0;
			return;
		}
		if (!s_armed_prev) {
			s_armed_prev = 1;
			s_phase = 0;
			s_step_start = now;
			s_stable = 0;
			return;
		}
		dur_ms = (s_phase == 1 || s_phase == 3 || s_phase == 5)
				 ? YB_YAW_DWELL_MS : YB_YAW_STOP_MS;
		elapsed_ms = (now - s_step_start) / FLIGHT_TICKS_PER_MS;
		if (s_phase < 6 && elapsed_ms >= dur_ms) {
			s_phase++;
			s_step_start += dur_ms * FLIGHT_TICKS_PER_MS;
			s_stable = 0;
			return;
		}
		s_stable = elapsed_ms >= YB_YAW_STABLE_MS;
	} else if (s_mode == YB_MODE_SAT_PERF) {
		s_phase = armed ? 1 : 0;
		s_armed_prev = armed;
	} else {
		s_phase = 0;
		s_armed_prev = armed;
	}
}

u8 YawBiasAllocBench_GetPwm(u16 pwm[4])
{
	u16 sp = 0;

	if (s_mode != YB_MODE_YAW_BIAS) {
		return 0;
	}
	if (s_armed) {
		sp = yb_phase_setpoint(s_phase);
	}
	pwm[0] = sp;
	pwm[1] = sp;
	pwm[2] = sp;
	pwm[3] = sp;
	s_setpoint = sp;
	// 诊断 PWM 模式不经过分配器，分配状态按全量记录。
	s_limited = 0;
	s_srp_q15 = 32768;
	s_syaw_q15 = 32768;
	s_segment = 0;
	return 1;
}

void YawBiasAllocBench_RecordMix(const MotorMixerOutput *mix)
{
	if (!mix) {
		return;
	}
	s_limited = mix->limited;
	s_srp_q15 = mix->s_rp_q15;
	s_syaw_q15 = mix->s_yaw_q15;
	s_segment = mix->segment;
}

void YawBiasAllocBench_TickStart(u32 now)
{
	s_tick_start = now;
	s_have_tick_start = 1;
}

void YawBiasAllocBench_AllocStart(u32 now)
{
	s_alloc_start = now;
	s_have_alloc_start = 1;
}

void YawBiasAllocBench_AllocEnd(u32 now, const MotorMixerOutput *mix)
{
	u32 us;

	if (!s_have_alloc_start) {
		return;
	}
	s_have_alloc_start = 0;
	us = yb_us16(yb_ticks_to_us(now - s_alloc_start));
	s_win_alloc_sum += us;
	s_win_alloc_n++;
	if (us > s_win_alloc_max) {
		s_win_alloc_max = us;
	}
	if (mix && mix->limited) {
		if (us > s_sat_alloc_max) {
			s_sat_alloc_max = us;
		}
	} else if (us > s_unsat_alloc_max) {
		s_unsat_alloc_max = us;
	}
	YawBiasAllocBench_RecordMix(mix);
}

void YawBiasAllocBench_TickEnd(u32 now, const u16 pwm[4], s32 yaw_target_q10,
							   s16 gyro_z_raw, s32 gyro_z_q10,
							   u16 missed_ticks)
{
	u32 tick_us;
	u16 missed_delta;

	if (!s_have_tick_start) {
		return;
	}
	s_have_tick_start = 0;
	tick_us = yb_us16(yb_ticks_to_us(now - s_tick_start));

	s_actual_pwm[0] = pwm[0];
	s_actual_pwm[1] = pwm[1];
	s_actual_pwm[2] = pwm[2];
	s_actual_pwm[3] = pwm[3];
	s_yaw_tgt_q10 = yaw_target_q10;
	s_gz_raw = gyro_z_raw;
	s_gz_q10 = gyro_z_q10;

	if (s_mode == YB_MODE_SAT_PERF) {
		s_win_tick_sum += tick_us;
		s_win_tick_n++;
		if (tick_us > s_win_tick_max) {
			s_win_tick_max = tick_us;
		}
		if (s_limited) {
			s_sat_ticks++;
			s_sat_run++;
			if (s_sat_run > s_sat_max_run) {
				s_sat_max_run = s_sat_run;
			}
			if (tick_us > s_sat_tick_max) {
				s_sat_tick_max = tick_us;
			}
		} else {
			s_sat_run = 0;
			if (tick_us > s_unsat_tick_max) {
				s_unsat_tick_max = tick_us;
			}
		}
		if (s_segment == 1) {
			s_seg1_ticks++;
		} else if (s_segment == 2) {
			s_seg2_ticks++;
		}
		missed_delta = (u16)(missed_ticks - s_last_missed);
		s_missed_total += missed_delta;
		s_last_missed = missed_ticks;
	}

	if (s_mode != YB_MODE_OFF) {
		s_win_ticks++;
		if (s_win_ticks >= YB_WINDOW_TICKS) {
			{
#ifdef FLIGHT_HOST_TEST
				char *frame = s_frame;
#else
				char *frame = (char *)UartIdleTxBuffer();
				if (!frame) {
					s_uart_drop++;
					frame = 0;
				}
#endif
				if (frame) {
					yb_send_frame(now, frame);
				}
			}
			yb_reset_window();
		}
	}
}

u8 YawBiasAllocBench_GetMode(void) { return s_mode; }
u8 YawBiasAllocBench_GetPhase(void) { return s_phase; }
u32 YawBiasAllocBench_GetUartDrop(void) { return s_uart_drop; }
u32 YawBiasAllocBench_GetSatTicks(void) { return s_sat_ticks; }
u32 YawBiasAllocBench_GetSatMaxRun(void) { return s_sat_max_run; }
u32 YawBiasAllocBench_GetSeg1Ticks(void) { return s_seg1_ticks; }
u32 YawBiasAllocBench_GetSeg2Ticks(void) { return s_seg2_ticks; }

#endif /* C_YAW_BIAS_ALLOC_BENCH */
