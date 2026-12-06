//********************************************************************
/*
 * HeightEstUart.c
 *
 * 高度估计台架诊断：200 Hz 姿态/垂直加速度/两级互补滤波，
 * 4 Hz 原始压力与定点温补压力，1 Hz 温度。
 *
 * 三条相对高度：
 *   - 固定参考温度气压高度：原始码 + 开始置零时的温度，走同一套出厂系数；
 *   - 实时温补气压高度：原始码 + 本样本实时温度；
 *   - 两级互补融合高度：实时温补高度做校正，有效 IMU 拍的垂直加速度做预测。
 *
 * 只做观测，不进入飞控、遥控、混控或电机输出。
 */
//********************************************************************
#include "FlightConfig.h"

#if C_HEIGHT_EST_UART_DIAG

#include "HeightEstUart.h"
#include "BaroFixed.h"
#include "BaroAltitude.h"
#include "AlphaBetaAlt.h"
#include "ImuMeasure.h"
#include "AttitudeEstimate.h"
#include "VerticalAccel.h"
#include "PressSen_Lpc2623.h"
#include "UserEuler.h"
#include "UserUart.h"
#include "my_t3488.h"

#ifdef HEIGHT_EST_UART_HOST_TEST
u32 HeightEstUart_TestClock(void);
#define HE_CLOCK() HeightEstUart_TestClock()
#else
#include "driver.h"
#define HE_CLOCK() clock_time()
#endif

#define HE_LOOP_HZ            C_HEIGHT_EST_LOOP_HZ
#define HE_PERIOD_TICKS       ((u32)CLOCK_SYS_CLOCK_HZ / HE_LOOP_HZ)
#define HE_PRESSURE_HZ        C_HEIGHT_EST_BARO_RATE
#define HE_PRESSURE_PERIOD    ((u32)CLOCK_SYS_CLOCK_HZ / HE_PRESSURE_HZ)
#define HE_POLL_TICKS         ((u32)C_HEIGHT_EST_POLL_MS * FLIGHT_TICKS_PER_MS)
#define HE_TEMP_MAX_AGE_TICKS ((u32)C_BARO_TEMP_MAX_AGE_MS * FLIGHT_TICKS_PER_MS)
#define HE_BIAS_TICKS         ((u32)C_AB_BIAS_STILL_MS * FLIGHT_TICKS_PER_MS)
#define HE_STATS_PERIOD       ((u32)C_HEIGHT_EST_STATS_MS * FLIGHT_TICKS_PER_MS)
#define HE_TELEM_DIV          C_HEIGHT_EST_TELEM_DIV

#define HE_VALID_FIXED        0x01u
#define HE_VALID_RT           0x02u
#define HE_VALID_ZERO         0x04u
#define HE_VALID_TEMP         0x08u
#define HE_VALID_CAL          0x10u
#define HE_VALID_IMU          0x20u
#define HE_VALID_BIAS         0x40u
#define HE_VALID_FUSED        0x80u

// BH α–β 估计快照有效位。
#define HE_BH_VALID           0x01u
#define HE_BH_ZERO            0x02u
#define HE_BH_BIAS            0x04u
#define HE_BH_HB              0x08u
#define HE_BH_EXPIRED         0x10u
#define HE_BH_READY           0x20u
#define HE_BH_IMU_GAP         0x40u
#define HE_BH_NO_VBARO        0x80u

static u8  s_inited;
static u8  s_cal_valid;
static u32 s_retry_tick;
static u32 s_cal_retry_tick;
static u32 s_next_tick;
static u32 s_press_poll;
static u32 s_stats_tick;
static u32 s_press_seq;
static u32 s_snap_seq;
static u32 s_stats_seq;
static u32 s_missed;
static u32 s_over5;
static u32 s_tx_drop;
static u32 s_az_n;
static u32 s_hb_n;
static u32 s_imu_max_ticks;
static u32 s_baro_max_ticks;
static u32 s_fusion_max_ticks;
static u32 s_uart_max_ticks;
static u32 s_full_max_ticks;

static ImuMeasure s_imu;
static AttitudeEstimate s_att;
static VerticalAccel s_vaccel;
static BaroAltitude s_fixed_alt;
static BaroAltitude s_rt_alt;
static BaroFixedCal_t s_cal;

static u8  s_have_temp;
static s32 s_temp_raw;
static u32 s_temp_tick;
static u8  s_temp_ref_valid;
static s32 s_temp_ref;

#if C_BARO_LPF_EN
static s32 s_lpf_rt_01pa;
static s32 s_lpf_fixed_01pa;
static u32 s_lpf_rt_tick;
static u32 s_lpf_fixed_tick;
static u8  s_lpf_rt_init;
static u8  s_lpf_fixed_init;
#endif

static u8  s_zero_ready;
static u32 s_zero_n;

static u8  s_bias_ready;
static s32 s_bias_sum_q16;
static s32 s_bias_q16;
static u32 s_bias_n;
static u32 s_bias_ticks;
static s32 s_prev_acc[3];
static u8  s_prev_ok;
static u8  s_still;
static AlphaBetaAltOut s_ab_out;

static u8  s_imu_div;
static u8  s_bp_sent;
static u8  s_ba_pending;
static u8  s_bh_pending;
static u8  s_bi_pending;
static u8  s_bs_pending;
static u8  s_bt_pending;
static struct {
	u32 tick;
	u32 seq;
	s32 q[4];
	s16 raw_acc[3];
} s_snap;

static char s_frame[128];

static char *he_put_u32(char *p, u32 v)
{
	char tmp[10];
	u8 n = 0;

	do {
		tmp[n++] = (char)('0' + (v % 10u));
		v /= 10u;
	} while (v && n < sizeof(tmp));
	while (n) {
		*p++ = tmp[--n];
	}
	return p;
}

static char *he_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return he_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return he_put_u32(p, (u32)v);
}

static char *he_put_hex32(char *p, u32 v)
{
	s8 i;

	for (i = 7; i >= 0; i--) {
		u8 nib = (u8)((v >> (i * 4)) & 0x0Fu);
		*p++ = (char)((nib < 10u) ? ('0' + nib) : ('A' + nib - 10u));
	}
	return p;
}

static char *he_put_str(char *p, const char *s)
{
	while (*s) {
		*p++ = *s++;
	}
	return p;
}

static u32 he_ticks_to_us(u32 ticks)
{
	return (ticks + FLIGHT_TICKS_PER_US / 2u) / FLIGHT_TICKS_PER_US;
}

static s32 he_mm_to_q16(s32 v)
{
	s32 whole = v / 1000;
	s32 frac = v % 1000;
	s32 q;

	if (frac >= 0) {
		q = (frac * 65536 + 500) / 1000;
	} else {
		q = (frac * 65536 - 500) / 1000;
	}
	return whole * 65536 + q;
}

static s32 he_q16_to_mm(s32 q16)
{
	s32 whole = q16 / 65536;
	s32 frac = q16 % 65536;

	return whole * 1000 + (frac * 1000) / 65536;
}

static char *he_format_bp(char *p, u32 tick, u32 seq, s32 raw,
						  u8 have_temp, s32 temp, u32 temp_tick,
						  u8 comp_valid, s32 comp,
						  u8 fixed_valid, s32 fixed_mm,
						  u8 rt_valid, s32 rt_mm, u8 valid)
{
	p = he_put_str(p, "BP,");
	p = he_put_hex32(p, tick);
	*p++ = ',';
	p = he_put_u32(p, seq);
	*p++ = ',';
	p = he_put_s32(p, raw);
	*p++ = ',';
	if (have_temp) {
		p = he_put_s32(p, temp);
		*p++ = ',';
		p = he_put_hex32(p, temp_tick);
		*p++ = ',';
	} else {
		*p++ = ',';
		*p++ = ',';
	}
	if (comp_valid) {
		p = he_put_s32(p, comp);
	}
	*p++ = ',';
	if (fixed_valid) {
		p = he_put_s32(p, fixed_mm);
	}
	*p++ = ',';
	if (rt_valid) {
		p = he_put_s32(p, rt_mm);
	}
	*p++ = ',';
	p = he_put_u32(p, valid);
	*p++ = '\n';
	*p = 0;
	return p;
}

static char *he_format_ba(char *p, u32 tick, u32 seq,
						  const s32 q[4], const s16 raw_acc[3], u8 valid)
{
	u8 i;

	p = he_put_str(p, "BA,");
	p = he_put_u32(p, tick);
	*p++ = ',';
	p = he_put_u32(p, seq);
	for (i = 0; i < 4; i++) {
		*p++ = ',';
		p = he_put_s32(p, q[i]);
	}
	for (i = 0; i < 3; i++) {
		*p++ = ',';
		p = he_put_s32(p, raw_acc[i]);
	}
	*p++ = ',';
	p = he_put_u32(p, valid);
	*p++ = '\n';
	*p = 0;
	return p;
}

static char *he_format_bh(char *p, u32 tick, u32 seq,
						  s32 hb_mm, s32 h_fused_mm, s32 h_out_mm,
						  s32 vz_mm_s, u8 flags)
{
	p = he_put_str(p, "BH,");
	p = he_put_hex32(p, tick);
	*p++ = ',';
	p = he_put_u32(p, seq);
	*p++ = ',';
	p = he_put_s32(p, hb_mm);
	*p++ = ',';
	p = he_put_s32(p, h_fused_mm);
	*p++ = ',';
	p = he_put_s32(p, h_out_mm);
	*p++ = ',';
	p = he_put_s32(p, vz_mm_s);
	*p++ = ',';
	p = he_put_u32(p, flags);
	*p++ = '\n';
	*p = 0;
	return p;
}

static char *he_format_bi(char *p, u32 tick, u32 seq, u32 hb_tick,
						  s32 v_baro_mm_s, s32 b_online, s32 residual_mm,
						  u32 dt_baro_ms, u8 flags)
{
	p = he_put_str(p, "BI,");
	p = he_put_hex32(p, tick);
	*p++ = ',';
	p = he_put_u32(p, seq);
	*p++ = ',';
	p = he_put_hex32(p, hb_tick);
	*p++ = ',';
	p = he_put_s32(p, v_baro_mm_s);
	*p++ = ',';
	p = he_put_s32(p, b_online);
	*p++ = ',';
	p = he_put_s32(p, residual_mm);
	*p++ = ',';
	p = he_put_u32(p, dt_baro_ms);
	*p++ = ',';
	p = he_put_u32(p, flags);
	*p++ = '\n';
	*p = 0;
	return p;
}

static char *he_format_bs(char *p, u32 tick, u32 seq, u32 zero_n,
						  u8 zero_ready, u8 imu_ready, u8 bias_ready,
						  u8 cal_valid, u32 az_n, u32 hb_n, u32 over5,
						  u32 missed, u32 tx_drop)
{
	p = he_put_str(p, "BS,");
	p = he_put_u32(p, tick);
	*p++ = ',';
	p = he_put_u32(p, seq);
	*p++ = ',';
	p = he_put_u32(p, zero_n);
	*p++ = ',';
	p = he_put_u32(p, zero_ready ? 1u : 0u);
	*p++ = ',';
	p = he_put_u32(p, imu_ready ? 1u : 0u);
	*p++ = ',';
	p = he_put_u32(p, bias_ready ? 1u : 0u);
	*p++ = ',';
	p = he_put_u32(p, cal_valid ? 1u : 0u);
	*p++ = ',';
	p = he_put_u32(p, az_n);
	*p++ = ',';
	p = he_put_u32(p, hb_n);
	*p++ = ',';
	p = he_put_u32(p, over5);
	*p++ = ',';
	p = he_put_u32(p, missed);
	*p++ = ',';
	p = he_put_u32(p, tx_drop);
	*p++ = '\n';
	*p = 0;
	return p;
}

static char *he_format_bt(char *p, u32 tick, u32 seq,
						  u32 imu_us, u32 baro_us, u32 fusion_us,
						  u32 uart_us, u32 full_us)
{
	p = he_put_str(p, "BT,");
	p = he_put_u32(p, tick);
	*p++ = ',';
	p = he_put_u32(p, seq);
	*p++ = ',';
	p = he_put_u32(p, imu_us);
	*p++ = ',';
	p = he_put_u32(p, baro_us);
	*p++ = ',';
	p = he_put_u32(p, fusion_us);
	*p++ = ',';
	p = he_put_u32(p, uart_us);
	*p++ = ',';
	p = he_put_u32(p, full_us);
	*p++ = '\n';
	*p = 0;
	return p;
}

static u8 he_send(char *buf, char *end)
{
	u32 t0 = HE_CLOCK();
	u8 ok;
	u32 dt;

	ok = UartTrySend((unsigned char *)buf, (unsigned char)(end - buf));
	dt = HE_CLOCK() - t0;
	if (dt > s_uart_max_ticks) {
		s_uart_max_ticks = dt;
	}
	if (!ok) {
		s_tx_drop++;
	}
	return ok;
}

static void he_init_once(u32 now)
{
	u8 rb = 0;

	if ((s32)(now - s_retry_tick) < 0) {
		return;
	}
	s_retry_tick = now + CLOCK_SYS_CLOCK_HZ;

	if (t3488_bench_init(C_GYRO_LPF_SEL, &rb)) {
		return;
	}
	if (LPC2623_CheckId()) {
		return;
	}
	LPC2623_rateset(PRESSURE_SENSOR, HE_PRESSURE_HZ, C_BARO_OSR);
	LPC2623_rateset(TEMPERATURE_SENSOR, C_HEIGHT_EST_TEMP_RATE,
					C_BARO_TEMP_OSR);
	LPC2623_start_continuous(CONTINUOUS_P_AND_T);

	s_cal_valid = (BaroFixed_LoadCalibration(&s_cal) == 0) ? 1u : 0u;
	s_cal_retry_tick = now + CLOCK_SYS_CLOCK_HZ;

	ImuMeasure_Init(&s_imu);
	AttitudeEstimate_Init(&s_att);
	VerticalAccel_Init(&s_vaccel);
	BaroAltitude_Init(&s_fixed_alt);
	BaroAltitude_Init(&s_rt_alt);
	AlphaBetaAlt_Init();
	s_inited = 1;
	s_next_tick = now + HE_PERIOD_TICKS;
	s_press_poll = now;
	s_stats_tick = now + HE_STATS_PERIOD + 2u * HE_PERIOD_TICKS;
}

static void he_retry_cal(u32 now)
{
	if (!s_cal_valid && (s32)(now - s_cal_retry_tick) >= 0) {
		s_cal_retry_tick = now + CLOCK_SYS_CLOCK_HZ;
		if (BaroFixed_LoadCalibration(&s_cal) == 0) {
			s_cal_valid = 1;
		}
	}
}

static void he_imu_step(void)
{
	u32 t0 = HE_CLOCK();
	u32 t1;
	ImuSample imu;
	u8 read_fail;
	u8 att_updated = 0;
	u8 still = 0;
	u8 az_valid = 0;
	s32 az_q16 = 0;

	read_fail = ImuMeasure_Update(&s_imu, &imu);
	if (!read_fail) {
		still = Euler_IsStill(imu.acc_mg, imu.gyro_q10,
							  s_prev_acc, s_prev_ok);
		s_prev_acc[0] = imu.acc_mg[0];
		s_prev_acc[1] = imu.acc_mg[1];
		s_prev_acc[2] = imu.acc_mg[2];
		s_prev_ok = 1;
		s_still = still;

		att_updated = AttitudeEstimate_Update(&s_att, imu.acc_mg,
											  imu.gyro_q10, imu.tick,
											  imu.dt_ticks);
		if (att_updated
			&& imu.dt_ticks <= (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US
			&& AttitudeEstimate_IsReady(&s_att)
			&& VerticalAccel_Update(&s_vaccel,
				AttitudeEstimate_GetState(&s_att),
				imu.acc_mg, imu.tick, imu.tick, 1, 1)) {
			az_q16 = he_mm_to_q16(s_vaccel.az_mm_s2);
			az_valid = 1;

			if (!s_bias_ready) {
				if (!still) {
					s_bias_sum_q16 = 0;
					s_bias_n = 0;
					s_bias_ticks = 0;
				} else {
					s_bias_sum_q16 += az_q16;
					s_bias_n++;
					s_bias_ticks += imu.dt_ticks;
					if (s_bias_ticks >= HE_BIAS_TICKS && s_bias_n > 0) {
						s_bias_q16 = s_bias_sum_q16 / (s32)s_bias_n;
						s_bias_ready = 1;
					}
				}
			} else {
				// 旧 TwoStage 对照已从本诊断撤掉；这里只统计有效 AZ 拍数。
				s_az_n++;
			}
		}

		AlphaBetaAlt_OnImu(HE_CLOCK(), imu.tick, imu.dt_ticks,
						   az_q16, az_valid,
						   AttitudeEstimate_IsReady(&s_att), still);

		if (att_updated) {
			s_imu_div++;
			if (s_imu_div >= HE_TELEM_DIV) {
				const euler_q_t *q = AttitudeEstimate_GetState(&s_att);
				u8 i;

				s_imu_div = 0;
				s_snap.tick = imu.tick;
				s_snap.seq = ++s_snap_seq;
				for (i = 0; i < 4; i++) {
					s_snap.q[i] = q->q[i];
				}
				for (i = 0; i < 3; i++) {
					s_snap.raw_acc[i] = imu.raw_acc[i];
				}
				s_ba_pending = 1;
				s_bh_pending = 1;
				s_bi_pending = 1;
			}
		}
	}

	t1 = HE_CLOCK() - t0;
	if (t1 > s_imu_max_ticks) {
		s_imu_max_ticks = t1;
	}
}

#if C_BARO_LPF_EN
// 可选一阶气压低通；时间常数单位 ms，用实际样本间隔，默认构建不编译。
static s32 he_baro_lpf(s32 *state, u32 *last_tick, u8 *inited, s32 value,
					   u32 tick)
{
	u32 dt_ms;
	s32 delta;

	if (!*inited) {
		*state = value;
		*last_tick = tick;
		*inited = 1;
		return value;
	}
	dt_ms = (tick - *last_tick) / FLIGHT_TICKS_PER_MS;
	*last_tick = tick;
	if (!dt_ms) dt_ms = 1;
	if (dt_ms > 4u * C_BARO_LPF_TAU_MS) {
		*state = value;
		return value;
	}
	delta = value - *state;
	*state += (delta * (s32)dt_ms) / (s32)(C_BARO_LPF_TAU_MS + dt_ms);
	return *state;
}
#endif

static void he_baro_step(u32 now)
{
	u32 t0 = HE_CLOCK();
	u32 tick;
	u8 ready = 0;
	u8 comp_rt_ok = 0;
	u8 comp_fixed_ok = 0;
	u8 fixed_valid = 0;
	u8 rt_valid = 0;
	u8 valid = 0;
	s32 raw = 0;
	s32 temp = 0;
	s32 comp_rt = 0;
	s32 comp_fixed = 0;
	BaroMeasureSample sample;
	char *p;

	if (LPC2623_ReadReady(&ready)) {
		s_press_poll = now + HE_POLL_TICKS;
		return;
	}
	if (ready & LPC2623_TEMP_READY) {
		if (LPC2623_ReadTempRaw(&temp) == 0) {
			s_temp_raw = temp;
			s_temp_tick = HE_CLOCK();
			s_have_temp = 1;
		}
	}
	if (!(ready & LPC2623_PRESSURE_READY)) {
		s_press_poll = now + HE_POLL_TICKS;
		return;
	}
	if (LPC2623_ReadRaw(&raw)) {
		s_press_poll = now + HE_POLL_TICKS;
		return;
	}
	tick = HE_CLOCK();
	s_press_seq++;
	s_press_poll = tick + HE_PRESSURE_PERIOD;

	if (s_have_temp && (u32)(tick - s_temp_tick) <= HE_TEMP_MAX_AGE_TICKS
		&& s_cal_valid) {
		if (BaroFixed_Compensate01Pa(raw, s_temp_raw, &s_cal, &comp_rt)
			== BARO_FIXED_OK) {
			comp_rt_ok = 1;
		}
	}
	if (!s_temp_ref_valid && comp_rt_ok) {
		// 开始置零时锁定固定参考温度。
		s_temp_ref = s_temp_raw;
		s_temp_ref_valid = 1;
	}
	if (s_temp_ref_valid && s_cal_valid) {
		if (BaroFixed_Compensate01Pa(raw, s_temp_ref, &s_cal, &comp_fixed)
			== BARO_FIXED_OK) {
			comp_fixed_ok = 1;
		}
	}

#if C_BARO_LPF_EN
	if (comp_rt_ok) {
		comp_rt = he_baro_lpf(&s_lpf_rt_01pa, &s_lpf_rt_tick,
							  &s_lpf_rt_init, comp_rt, tick);
	}
	if (comp_fixed_ok) {
		comp_fixed = he_baro_lpf(&s_lpf_fixed_01pa, &s_lpf_fixed_tick,
								 &s_lpf_fixed_init, comp_fixed, tick);
	}
#endif

	sample.tick = tick;
	sample.sequence = s_press_seq;
	sample.raw_pressure = raw;
	sample.raw_temp = s_temp_raw;
	sample.temp_tick = s_temp_tick;

	if (!s_zero_ready) {
		if (comp_fixed_ok && comp_rt_ok) {
			sample.pressure_01pa = comp_fixed;
			BaroAltitude_Update(&s_fixed_alt, &sample, tick, 1);
			sample.pressure_01pa = comp_rt;
			BaroAltitude_Update(&s_rt_alt, &sample, tick, 1);
			s_zero_n = s_rt_alt.zero_count;
			if (s_fixed_alt.zero_ready && s_rt_alt.zero_ready) {
				s_zero_ready = 1;
			}
		} else {
			sample.pressure_01pa = 0;
			BaroAltitude_Update(&s_fixed_alt, &sample, tick, 0);
			BaroAltitude_Update(&s_rt_alt, &sample, tick, 0);
		}
	} else {
		if (comp_fixed_ok) {
			sample.pressure_01pa = comp_fixed;
			fixed_valid = BaroAltitude_Update(&s_fixed_alt, &sample, tick, 1);
		} else {
			sample.pressure_01pa = 0;
			BaroAltitude_Update(&s_fixed_alt, &sample, tick, 0);
		}
		if (comp_rt_ok) {
			sample.pressure_01pa = comp_rt;
			rt_valid = BaroAltitude_Update(&s_rt_alt, &sample, tick, 1);
		} else {
			sample.pressure_01pa = 0;
			BaroAltitude_Update(&s_rt_alt, &sample, tick, 0);
		}
	}

	if (comp_rt_ok) {
		u32 tf0 = HE_CLOCK();
		u32 tf1;

		// α–β 估计器用实时温补压力自己建立 32 点零点；旧 BaroAltitude 仅供
		// BP 里的固定/实时高度显示，两套零点互不覆盖。
		AlphaBetaAlt_OnBaro(tick, tick, s_press_seq, comp_rt, 1, s_still);
		AlphaBetaAlt_Get(tick, &s_ab_out);
		if (s_ab_out.hb_valid) {
			// 本诊断不再维护 K3 8 点斜率，也不运行旧 TwoStage 对照。
			s_hb_n++;
		}
		tf1 = HE_CLOCK() - tf0;
		if (tf1 > s_fusion_max_ticks) {
			s_fusion_max_ticks = tf1;
		}
	}

	if (fixed_valid) valid |= HE_VALID_FIXED;
	if (rt_valid) valid |= HE_VALID_RT;
	if (s_zero_ready) valid |= HE_VALID_ZERO;
	if (comp_rt_ok) valid |= HE_VALID_TEMP;
	if (s_cal_valid) valid |= HE_VALID_CAL;
	if (AttitudeEstimate_IsReady(&s_att)) valid |= HE_VALID_IMU;
	if (s_bias_ready) valid |= HE_VALID_BIAS;
	if (s_ab_out.valid) valid |= HE_VALID_FUSED;

	{
		u32 baro_dt = HE_CLOCK() - t0;

		if (baro_dt > s_baro_max_ticks) {
			s_baro_max_ticks = baro_dt;
		}
	}

	p = he_format_bp(s_frame, tick, s_press_seq, raw,
					 s_have_temp, s_temp_raw, s_temp_tick,
					 comp_rt_ok, comp_rt,
					 fixed_valid, s_fixed_alt.hb_mm,
					 rt_valid, s_rt_alt.hb_mm, valid);
	s_bp_sent = he_send(s_frame, p);
}

static u8 he_send_ba(void)
{
	char *p = he_format_ba(s_frame, s_snap.tick, s_snap.seq, s_snap.q,
						   s_snap.raw_acc, 1);
	return he_send(s_frame, p);
}

static u8 he_ab_flags(void)
{
	u8 flags = 0;

	if (s_ab_out.valid) flags |= HE_BH_VALID;
	if (s_ab_out.zero_ready) flags |= HE_BH_ZERO;
	if (s_ab_out.bias_ready) flags |= HE_BH_BIAS;
	if (s_ab_out.hb_valid) flags |= HE_BH_HB;
	if (s_ab_out.baro_expired) flags |= HE_BH_EXPIRED;
	if (s_ab_out.ready) flags |= HE_BH_READY;
	if (s_ab_out.imu_gap) flags |= HE_BH_IMU_GAP;
	return flags;
}

static u8 he_send_bh(u32 now)
{
	char *p;

	AlphaBetaAlt_Get(now, &s_ab_out);
	p = he_format_bh(s_frame, s_snap.tick, s_snap.seq,
					 s_ab_out.hb_mm,
					 he_q16_to_mm(s_ab_out.h_fused_q16),
					 he_q16_to_mm(s_ab_out.h_out_q16),
					 he_q16_to_mm(s_ab_out.vz_q16),
					 he_ab_flags());
	return he_send(s_frame, p);
}

static u8 he_send_bi(u32 now)
{
	u8 flags;
	char *p;

	AlphaBetaAlt_Get(now, &s_ab_out);
	// 保留旧 BI 字段位置；v_baro 不再提供，用 0 和 flags bit7 明确标记。
	flags = (u8)(he_ab_flags() | HE_BH_NO_VBARO);
	p = he_format_bi(s_frame, s_snap.tick, s_snap.seq, s_ab_out.hb_tick,
					 0, s_ab_out.b_online_q16,
					 s_ab_out.residual_mm,
					 s_ab_out.dt_baro_ticks / FLIGHT_TICKS_PER_MS,
					 flags);
	return he_send(s_frame, p);
}

static u8 he_send_bs(u32 now)
{
	char *p = he_format_bs(s_frame, now, s_stats_seq, s_zero_n, s_zero_ready,
						   AttitudeEstimate_IsReady(&s_att), s_bias_ready,
						   s_cal_valid, s_az_n, s_hb_n,
						   s_over5, s_missed, s_tx_drop);
	return he_send(s_frame, p);
}

static u8 he_send_bt(u32 now)
{
	char *p = he_format_bt(s_frame, now, s_stats_seq,
						   he_ticks_to_us(s_imu_max_ticks),
						   he_ticks_to_us(s_baro_max_ticks),
						   he_ticks_to_us(s_fusion_max_ticks),
						   he_ticks_to_us(s_uart_max_ticks),
						   he_ticks_to_us(s_full_max_ticks));
	return he_send(s_frame, p);
}

void HeightEstUart_Init(void)
{
	s_inited = 0;
	s_cal_valid = 0;
	s_retry_tick = 0;
	s_cal_retry_tick = 0;
	s_next_tick = 0;
	s_press_poll = 0;
	s_stats_tick = 0;
	s_press_seq = 0;
	s_snap_seq = 0;
	s_stats_seq = 0;
	s_missed = 0;
	s_over5 = 0;
	s_tx_drop = 0;
	s_az_n = 0;
	s_hb_n = 0;
	s_imu_max_ticks = 0;
	s_baro_max_ticks = 0;
	s_fusion_max_ticks = 0;
	s_uart_max_ticks = 0;
	s_full_max_ticks = 0;
	s_have_temp = 0;
	s_temp_raw = 0;
	s_temp_tick = 0;
	s_temp_ref_valid = 0;
	s_temp_ref = 0;
#if C_BARO_LPF_EN
	s_lpf_rt_01pa = 0;
	s_lpf_fixed_01pa = 0;
	s_lpf_rt_tick = 0;
	s_lpf_fixed_tick = 0;
	s_lpf_rt_init = 0;
	s_lpf_fixed_init = 0;
#endif
	s_zero_ready = 0;
	s_zero_n = 0;
	s_bias_ready = 0;
	s_bias_sum_q16 = 0;
	s_bias_q16 = 0;
	s_bias_n = 0;
	s_bias_ticks = 0;
	s_prev_acc[0] = 0;
	s_prev_acc[1] = 0;
	s_prev_acc[2] = 0;
	s_prev_ok = 0;
	s_imu_div = 0;
	s_bp_sent = 0;
	s_ba_pending = 0;
	s_bh_pending = 0;
	s_bi_pending = 0;
	s_bs_pending = 0;
	s_bt_pending = 0;
}

void HeightEstUart_Process(void)
{
	u32 now;
	u32 tx_now;
	u32 t_start;
	u32 t_end;
	u32 full_ticks;

	if (!s_inited) {
		he_init_once(HE_CLOCK());
		return;
	}

	now = HE_CLOCK();
	if ((s32)(now - s_next_tick) < 0) {
		return;
	}
	t_start = now;
	s_next_tick += HE_PERIOD_TICKS;
	if ((s32)(now - s_next_tick) >= 0) {
		s_missed += (now - s_next_tick + HE_PERIOD_TICKS - 1u)
					/ HE_PERIOD_TICKS;
		s_next_tick = now + HE_PERIOD_TICKS;
	}

	s_bp_sent = 0;
	he_retry_cal(now);
	he_imu_step();
	if ((s32)(now - s_press_poll) >= 0) {
		he_baro_step(now);
	}
	// 采样完成后的板端时钟；BH/BI 的过期判断必须走在 IMU 样本之后。
	tx_now = HE_CLOCK();
	if ((s32)(now - s_stats_tick) >= 0) {
		s_stats_seq++;
		s_stats_tick = now + HE_STATS_PERIOD + 2u * HE_PERIOD_TICKS;
		s_bs_pending = 1;
	}

	// 每个 5 ms 拍最多启动一帧，避免 BP/BA/BH/BI/BS/BT 同一拍占满 UART。
	// UART 忙时保留 pending，下一拍再试；采样和滤波不受影响。
	if (s_ba_pending && !s_bp_sent && uart_send_end) {
		if (he_send_ba()) {
			s_ba_pending = 0;
		}
	}
	if (s_bh_pending && !s_bp_sent && uart_send_end) {
		if (he_send_bh(tx_now)) {
			s_bh_pending = 0;
		}
	}
	if (s_bi_pending && !s_bp_sent && uart_send_end) {
		if (he_send_bi(tx_now)) {
			s_bi_pending = 0;
		}
	}
	if (s_bs_pending && !s_bp_sent && uart_send_end) {
		if (he_send_bs(now)) {
			s_bs_pending = 0;
			s_bt_pending = 1;
		}
	}
	if (s_bt_pending && !s_bp_sent && uart_send_end) {
		if (he_send_bt(now)) {
			s_bt_pending = 0;
		}
	}

	t_end = HE_CLOCK();
	full_ticks = t_end - t_start;
	if (full_ticks > s_full_max_ticks) {
		s_full_max_ticks = full_ticks;
	}
	if (full_ticks > 5u * FLIGHT_TICKS_PER_MS) {
		s_over5++;
	}
}

#ifdef HEIGHT_EST_UART_HOST_TEST
u16 HeightEstUart_TestFormatBp(char *buf, u32 tick, u32 seq, s32 raw,
							   u8 have_temp, s32 temp, u32 temp_tick,
							   u8 comp_valid, s32 comp,
							   u8 fixed_valid, s32 fixed_mm,
							   u8 rt_valid, s32 rt_mm, u8 valid)
{
	char *p = he_format_bp(buf, tick, seq, raw, have_temp, temp, temp_tick,
						   comp_valid, comp, fixed_valid, fixed_mm,
						   rt_valid, rt_mm, valid);
	return (u16)(p - buf);
}

u16 HeightEstUart_TestFormatBa(char *buf, u32 tick, u32 seq,
							   const s32 q[4], const s16 raw_acc[3], u8 valid)
{
	char *p = he_format_ba(buf, tick, seq, q, raw_acc, valid);
	return (u16)(p - buf);
}

u16 HeightEstUart_TestFormatBh(char *buf, u32 tick, u32 seq,
							   s32 hb_mm, s32 h_fused_mm, s32 h_out_mm,
							   s32 vz_mm_s, u8 flags)
{
	char *p = he_format_bh(buf, tick, seq, hb_mm, h_fused_mm,
						   h_out_mm, vz_mm_s, flags);
	return (u16)(p - buf);
}

u16 HeightEstUart_TestFormatBi(char *buf, u32 tick, u32 seq, u32 hb_tick,
							   s32 v_baro_mm_s, s32 b_online,
							   s32 residual_mm, u32 dt_baro_ms, u8 flags)
{
	char *p = he_format_bi(buf, tick, seq, hb_tick, v_baro_mm_s, b_online,
						   residual_mm, dt_baro_ms, flags);
	return (u16)(p - buf);
}

u16 HeightEstUart_TestFormatBs(char *buf, u32 tick, u32 seq, u32 zero_n,
							   u8 zero_ready, u8 imu_ready, u8 bias_ready,
							   u8 cal_valid, u32 az_n, u32 hb_n, u32 over5,
							   u32 missed, u32 tx_drop)
{
	char *p = he_format_bs(buf, tick, seq, zero_n, zero_ready, imu_ready,
						   bias_ready, cal_valid, az_n, hb_n,
						   over5, missed, tx_drop);
	return (u16)(p - buf);
}

u16 HeightEstUart_TestFormatBt(char *buf, u32 tick, u32 seq,
							   u32 imu_us, u32 baro_us, u32 fusion_us,
							   u32 uart_us, u32 full_us)
{
	char *p = he_format_bt(buf, tick, seq, imu_us, baro_us, fusion_us,
						   uart_us, full_us);
	return (u16)(p - buf);
}
#endif

#endif /* C_HEIGHT_EST_UART_DIAG */
