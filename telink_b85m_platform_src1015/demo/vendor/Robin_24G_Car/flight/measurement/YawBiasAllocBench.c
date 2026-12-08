/*
 * YawBiasAllocBench.c
 *
 * 联合台架诊断拆成两个独立构建：
 *   C_YAW_BIAS_BENCH=1   偏航陀螺零偏测量，只发 YBS，解锁后自动跑一次
 *                        0 → 176 → 0 → 230 → 0 → 176 → 0；
 *   C_ALLOC_PERF_BENCH=1 持续饱和性能测量，只发 YBA，解锁后直接走正式
 *                        控制链，由遥控杆触发饱和。
 *
 * 两个宏默认都为 0，且不能同时打开。正式基线不编译本文件内容。
 *
 * 诊断帧（10 Hz，非阻塞）：
 *   YBS,tick,seq,mode,phase,stable,setpoint,p0..p3,gz_raw,gz_q10,ytgt,
 *       temp_valid,temp,valid_n,gz_raw_mean,gz_q10_mean,
 *       run_state,step,step_total,step_mask,missing_mask
 *   YBA,tick,seq,mode,phase,lim,srp,syaw,seg,win,amean,amax,tmean,tmax,
 *       uamax,samax,utmax,stmax,sat,satrun,s1,s2,udrop,miss,
 *       base_pwm,p0..p3,over5,deadline
 */
#include "FlightConfig.h"

#if C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH

#include "YawBiasAllocBench.h"

extern volatile unsigned char uart_send_end;
extern unsigned int clock_time(void);
u8 UartTrySend(unsigned char *dat, unsigned char len);
#ifndef FLIGHT_HOST_TEST
unsigned char *UartIdleTxBuffer(void);
#endif

#if C_ALLOC_PERF_BENCH
#define YB_FRAME_MAX 164
#else
#define YB_FRAME_MAX 152
#endif

#ifdef FLIGHT_HOST_TEST
static char s_frame[YB_FRAME_MAX];
#endif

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

/* ---------------- 公共状态 ---------------- */
static u16 s_seq;
static u16 s_uart_drop;
static u8 s_frame_ticks;
static u32 s_tick_start;
static u8 s_have_tick_start;
static u32 s_deadline;
static u8 s_phase;
static u16 s_setpoint;

static u16 s_last_setpoint;
static u8 s_last_phase;
static u8 s_last_stable;
static u16 s_last_pwm[4];
static u16 s_last_base_pwm;
static s16 s_last_yaw_tgt_q10;
static s16 s_last_gz_raw;
static s32 s_last_gz_q10;

#if C_YAW_BIAS_BENCH
/* 偏航零偏自动档位。 */
static u8 s_run_state;
static u8 s_step;
static u8 s_step_mask;
static u8 s_missing_mask;
static u8 s_stable;
static u8 s_armed_prev;
static u32 s_step_start;

static u8 s_last_run_state;
static u8 s_last_step;
static u8 s_last_step_mask;
static u8 s_last_missing_mask;

/* YBS 稳定窗口：不跨档，不含 IMU 失败或换档过渡拍。 */
static u16 s_yb_valid_n;
static s32 s_yb_raw_sum;
static s32 s_yb_q10_sum;
static u16 s_yb_last_setpoint;
static u8 s_yb_have_setpoint;

static const u16 s_seq_pwm[YB_SEQ_STEPS] = {
	0u, YB_YAW_PWM_LOW, 0u, YB_YAW_PWM_HIGH, 0u, YB_YAW_PWM_LOW, 0u
};

static u32 yb_step_ms(u8 step)
{
	return (step == 1u || step == 3u || step == 5u)
		   ? YB_YAW_DWELL_MS : YB_YAW_STOP_MS;
}

static void yb_reset_yb_window(void)
{
	s_yb_valid_n = 0;
	s_yb_raw_sum = 0;
	s_yb_q10_sum = 0;
	s_yb_have_setpoint = 0;
}
#else
/* 饱和性能窗口和累计统计。 */
static u8 s_limited;
static u16 s_srp_q15;
static u16 s_syaw_q15;
static u8 s_segment;
static u16 s_alloc_us;
static u32 s_alloc_start;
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
static u32 s_missed_total;
static u16 s_last_missed;
static u32 s_over5_ticks;
static u32 s_deadline_miss_ticks;

/* 本轮统计只用安全门之后的 armed 状态。 */
static u8 s_stat_armed;
static u8 s_pending_armed;
static u16 s_pending_tick_us;
static u8 s_pending_limited;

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

static void yb_reset_round(void)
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
	s_over5_ticks = 0;
	s_deadline_miss_ticks = 0;
	s_pending_armed = 0;
	s_pending_tick_us = 0;
	s_pending_limited = 0;
	s_frame_ticks = 0;
}
#endif

static u8 yb_send_frame(u32 now, char *frame)
{
	char *p = frame;
	u32 n;
	u8 i;
#if C_ALLOC_PERF_BENCH
	u32 alloc_mean = 0;
	u32 tick_mean = 0;
#endif
#if C_YAW_BIAS_BENCH
	s32 raw_mean = 0;
	s32 q10_mean = 0;

	if (s_yb_valid_n) {
		raw_mean = s_yb_raw_sum / (s32)s_yb_valid_n;
		q10_mean = s_yb_q10_sum / (s32)s_yb_valid_n;
	}

	p = yb_put_str(p, "YBS,");
	p = yb_put_hex32(p, now);
	*p++ = ',';
	p = yb_put_u32(p, s_seq);
	*p++ = ',';
	p = yb_put_u32(p, 1u);
	*p++ = ',';
	p = yb_put_u32(p, s_last_phase);
	*p++ = ',';
	p = yb_put_u32(p, s_last_stable);
	*p++ = ',';
	p = yb_put_u32(p, s_last_setpoint);
	for (i = 0; i < 4; i++) {
		*p++ = ',';
		p = yb_put_u32(p, s_last_pwm[i]);
	}
	*p++ = ',';
	p = yb_put_s32_lim(p, s_last_gz_raw, 6);
	*p++ = ',';
	p = yb_put_s32_lim(p, s_last_gz_q10, 6);
	*p++ = ',';
	p = yb_put_s32_lim(p, s_last_yaw_tgt_q10, 6);
	// 当前 IMU 没有可直接读取的温度，temp_valid=0，温度字段留空。
	*p++ = ',';
	p = yb_put_u32(p, 0);
	*p++ = ',';
	*p++ = '-';
	*p++ = ',';
	p = yb_put_u32_lim(p, s_yb_valid_n, 5);
	*p++ = ',';
	p = yb_put_s32_lim(p, raw_mean, 6);
	*p++ = ',';
	p = yb_put_s32_lim(p, q10_mean, 6);
	*p++ = ',';
	p = yb_put_u32(p, s_last_run_state);
	*p++ = ',';
	p = yb_put_u32(p, s_last_step);
	*p++ = ',';
	p = yb_put_u32(p, YB_SEQ_STEPS);
	*p++ = ',';
	p = yb_put_u32_lim(p, s_last_step_mask, 3);
	*p++ = ',';
	p = yb_put_u32_lim(p, s_last_missing_mask, 3);
#else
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
	p = yb_put_u32(p, 2u);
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
	*p++ = ',';
	p = yb_put_u32(p, s_last_base_pwm);
	for (i = 0; i < 4; i++) {
		*p++ = ',';
		p = yb_put_u32(p, s_last_pwm[i]);
	}
	*p++ = ',';
	p = yb_put_u32_lim(p, s_over5_ticks, 6);
	*p++ = ',';
	p = yb_put_u32_lim(p, s_deadline_miss_ticks, 6);
#endif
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
	u8 i;

	s_seq = 0;
	s_uart_drop = 0;
	s_frame_ticks = 0;
	s_tick_start = now;
	s_have_tick_start = 0;
	s_deadline = now;
	s_setpoint = 0;
	s_last_setpoint = 0;
	s_last_phase = 0;
	s_last_stable = 0;
	s_last_base_pwm = 0;
	s_last_yaw_tgt_q10 = 0;
	s_last_gz_raw = 0;
	s_last_gz_q10 = 0;
	for (i = 0; i < 4; i++) {
		s_last_pwm[i] = 0;
	}
#if C_YAW_BIAS_BENCH
	s_run_state = YB_RUN_WAIT;
	s_step = 0;
	s_step_mask = 0;
	s_missing_mask = 0;
	s_stable = 0;
	s_armed_prev = 0;
	s_step_start = now;
	s_last_run_state = YB_RUN_WAIT;
	s_last_step = 0;
	s_last_step_mask = 0;
	s_last_missing_mask = 0;
	yb_reset_yb_window();
#else
	s_phase = 0;
	s_limited = 0;
	s_srp_q15 = 32768;
	s_syaw_q15 = 32768;
	s_segment = 0;
	s_alloc_us = 0;
	s_alloc_start = now;
	s_have_alloc_start = 0;
	s_stat_armed = 0;
	yb_reset_round();
#endif
}

void YawBiasAllocBench_Service(u32 now, u8 armed)
{
#if C_YAW_BIAS_BENCH
	if (!armed) {
		if (s_run_state == YB_RUN_RUNNING) {
			s_run_state = YB_RUN_ABORT;
			s_missing_mask = (u8)(0x7Fu & ~s_step_mask);
		}
		s_stable = 0;
		s_setpoint = 0;
		s_armed_prev = 0;
		s_phase = s_step;
		return;
	}
	if (!s_armed_prev) {
		// 原有低杆解锁动作启动一轮自动档位。
		s_armed_prev = 1;
		s_run_state = YB_RUN_RUNNING;
		s_step = 0;
		s_step_start = now;
		s_step_mask = 0;
		s_missing_mask = 0;
		s_stable = 0;
		yb_reset_yb_window();
		s_setpoint = s_seq_pwm[0];
		s_phase = s_step;
		return;
	}
	if (s_run_state == YB_RUN_RUNNING) {
		u32 dur = yb_step_ms(s_step) * FLIGHT_TICKS_PER_MS;
		u32 elapsed = now - s_step_start;

		if (elapsed >= dur) {
			s_step++;
			if (s_step >= YB_SEQ_STEPS) {
				s_step = YB_SEQ_STEPS - 1;
				s_run_state = YB_RUN_DONE;
				s_missing_mask = (u8)(0x7Fu & ~s_step_mask);
				s_setpoint = 0;
				s_stable = 0;
			} else {
				s_step_start += dur;
				s_setpoint = s_seq_pwm[s_step];
				s_stable = 0;
			}
		} else {
			s_stable = (elapsed
						>= YB_YAW_STABLE_MS * FLIGHT_TICKS_PER_MS);
			s_setpoint = s_seq_pwm[s_step];
		}
	} else {
		s_setpoint = 0;
		s_stable = 0;
	}
	s_phase = s_step;
#else
	(void)now;
	s_phase = armed ? 1u : 0u;
#endif
}

#if C_YAW_BIAS_BENCH
u8 YawBiasAllocBench_GetPwm(u16 pwm[4])
{
	pwm[0] = s_setpoint;
	pwm[1] = s_setpoint;
	pwm[2] = s_setpoint;
	pwm[3] = s_setpoint;
	return 1;
}
#else
void YawBiasAllocBench_RecordMix(const MotorMixerOutput *mix)
{
	if (!mix) {
		return;
	}
	s_limited = mix->limited;
	// 正式分配已取消退让权重；诊断帧保留旧字段，固定为全量。
	s_srp_q15 = 32768;
	s_syaw_q15 = 32768;
	s_segment = 0;
}

void YawBiasAllocBench_AllocStart(u32 now)
{
	s_alloc_start = now;
	s_have_alloc_start = 1;
}

void YawBiasAllocBench_AllocEnd(u32 now, const MotorMixerOutput *mix)
{
	if (!s_have_alloc_start) {
		return;
	}
	s_have_alloc_start = 0;
	s_alloc_us = yb_us16(yb_ticks_to_us(now - s_alloc_start));
	YawBiasAllocBench_RecordMix(mix);
}
#endif

void YawBiasAllocBench_TickStart(u32 now, u32 deadline)
{
	s_tick_start = now;
	s_deadline = deadline;
	s_have_tick_start = 1;
}

void YawBiasAllocBench_TickEnd(u32 now, const u16 pwm[4], u16 base_pwm,
							   s32 yaw_target_q10, s16 gyro_z_raw,
							   s32 gyro_z_q10, u8 imu_valid, u8 armed,
							   u16 missed_ticks)
{
	u8 i;
#if C_YAW_BIAS_BENCH
	if (!s_have_tick_start) {
		return;
	}
	s_have_tick_start = 0;

	if (!armed && s_run_state == YB_RUN_RUNNING) {
		s_run_state = YB_RUN_ABORT;
		s_missing_mask = (u8)(0x7Fu & ~s_step_mask);
		s_stable = 0;
		s_setpoint = 0;
	}

	if (!s_yb_have_setpoint || s_setpoint != s_yb_last_setpoint) {
		yb_reset_yb_window();
		s_yb_last_setpoint = s_setpoint;
		s_yb_have_setpoint = 1;
	}
	if (armed && s_run_state == YB_RUN_RUNNING && s_stable && imu_valid) {
		if (s_yb_valid_n < 60000u) {
			s_yb_valid_n++;
			s_yb_raw_sum += gyro_z_raw;
			s_yb_q10_sum += gyro_z_q10;
		}
		s_step_mask |= (u8)(1u << s_step);
	}

	if (s_frame_ticks >= YB_WINDOW_TICKS) {
#ifdef FLIGHT_HOST_TEST
		char *frame = s_frame;
#else
		char *frame = (char *)UartIdleTxBuffer();
		if (!frame) {
			s_uart_drop++;
		}
#endif
		if (frame) {
			yb_send_frame(now, frame);
		}
		s_frame_ticks = 0;
	}

	s_last_setpoint = s_setpoint;
	s_last_phase = s_phase;
	s_last_stable = s_stable;
	for (i = 0; i < 4; i++) {
		s_last_pwm[i] = pwm[i];
	}
	s_last_base_pwm = base_pwm;
	s_last_yaw_tgt_q10 = (s16)yaw_target_q10;
	s_last_gz_raw = gyro_z_raw;
	s_last_gz_q10 = gyro_z_q10;
	s_last_run_state = s_run_state;
	s_last_step = s_step;
	s_last_step_mask = s_step_mask;
	s_last_missing_mask = s_missing_mask;
	s_frame_ticks++;
#else
	u16 missed_delta;
	u16 tick_us;
	u32 now_after;

	if (!s_have_tick_start) {
		return;
	}
	s_have_tick_start = 0;

	// 以安全门之后的 armed 为准：解锁开始新一轮，统计只覆盖解锁拍。
	s_phase = armed ? 1u : 0u;
	if (armed && !s_stat_armed) {
		yb_reset_round();
		s_stat_armed = 1;
		s_last_missed = missed_ticks;
	} else if (!armed && s_stat_armed) {
		s_stat_armed = 0;
		// 冻结本轮结果：不重置窗口和累计值，后续帧仍可读最终汇总。
	}

	// 上一拍的整拍耗时在上一拍组帧/提交之后才测得，这里补进已完成窗口。
	if (s_pending_armed) {
		s_win_tick_sum += s_pending_tick_us;
		s_win_tick_n++;
		if (s_pending_tick_us > s_win_tick_max) {
			s_win_tick_max = s_pending_tick_us;
		}
		if (s_pending_limited) {
			if (s_pending_tick_us > s_sat_tick_max) {
				s_sat_tick_max = s_pending_tick_us;
			}
		} else if (s_pending_tick_us > s_unsat_tick_max) {
			s_unsat_tick_max = s_pending_tick_us;
		}
		s_pending_armed = 0;
	}

	// 10 Hz 帧只回传上一窗口已完成的统计；组帧/提交完成后再测本拍整拍耗时。
	if (s_frame_ticks >= YB_WINDOW_TICKS) {
#ifdef FLIGHT_HOST_TEST
		char *frame = s_frame;
#else
		char *frame = (char *)UartIdleTxBuffer();
		if (!frame) {
			s_uart_drop++;
		}
#endif
		if (frame) {
			yb_send_frame(now, frame);
		}
		s_frame_ticks = 0;
		if (s_stat_armed) {
			yb_reset_window();
		}
	}

	// 分配/饱和统计只在本拍安全门之后仍解锁时累计。
	if (armed && s_stat_armed) {
		s_win_alloc_sum += s_alloc_us;
		s_win_alloc_n++;
		if (s_alloc_us > s_win_alloc_max) {
			s_win_alloc_max = s_alloc_us;
		}
		if (s_limited) {
			s_sat_ticks++;
			s_sat_run++;
			if (s_sat_run > s_sat_max_run) {
				s_sat_max_run = s_sat_run;
			}
			if (s_alloc_us > s_sat_alloc_max) {
				s_sat_alloc_max = s_alloc_us;
			}
		} else {
			s_sat_run = 0;
			if (s_alloc_us > s_unsat_alloc_max) {
				s_unsat_alloc_max = s_alloc_us;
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
		s_win_ticks++;
	}

	// 保存本拍样本，下一帧使用。
	s_last_setpoint = s_setpoint;
	s_last_phase = s_phase;
	s_last_stable = 0;
	for (i = 0; i < 4; i++) {
		s_last_pwm[i] = pwm[i];
	}
	s_last_base_pwm = base_pwm;
	s_last_yaw_tgt_q10 = (s16)yaw_target_q10;
	s_last_gz_raw = gyro_z_raw;
	s_last_gz_q10 = gyro_z_q10;

	if (s_frame_ticks < 255u) {
		s_frame_ticks++;
	}

	// 整拍耗时：从控制拍开始到本拍诊断组帧和非阻塞 UART 提交完成之后。
	now_after = clock_time();
	tick_us = yb_us16(yb_ticks_to_us(now_after - s_tick_start));
	if (armed && s_stat_armed) {
		if (tick_us > FLIGHT_PERIOD_US) {
			s_over5_ticks++;
		}
		if ((s32)(now_after - s_deadline) > 0) {
			s_deadline_miss_ticks++;
		}
	}
	s_pending_tick_us = tick_us;
	s_pending_armed = armed && s_stat_armed;
	s_pending_limited = s_limited;
#endif
}

u32 YawBiasAllocBench_GetUartDrop(void) { return s_uart_drop; }

#if C_YAW_BIAS_BENCH
u8 YawBiasAllocBench_GetRunState(void) { return s_run_state; }
u8 YawBiasAllocBench_GetStep(void) { return s_step; }
u8 YawBiasAllocBench_GetStepMask(void) { return s_step_mask; }
u8 YawBiasAllocBench_GetMissingMask(void) { return s_missing_mask; }
#else
u8 YawBiasAllocBench_GetPhase(void) { return s_phase; }
u32 YawBiasAllocBench_GetSatTicks(void) { return s_sat_ticks; }
u32 YawBiasAllocBench_GetSatMaxRun(void) { return s_sat_max_run; }
u32 YawBiasAllocBench_GetSeg1Ticks(void) { return s_seg1_ticks; }
u32 YawBiasAllocBench_GetSeg2Ticks(void) { return s_seg2_ticks; }
u32 YawBiasAllocBench_GetOver5Ticks(void) { return s_over5_ticks; }
u32 YawBiasAllocBench_GetDeadlineMissTicks(void) { return s_deadline_miss_ticks; }
#endif

#endif /* C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH */
