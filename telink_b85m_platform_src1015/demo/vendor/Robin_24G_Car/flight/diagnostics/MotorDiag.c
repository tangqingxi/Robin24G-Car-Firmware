#include "FlightConfig.h"

#if C_HEIGHT_EST_MOTOR_DIAG
#include "MotorDiag.h"
#include "AlphaBetaAlt.h"
#include "VerticalAccel.h"
#include "UserUart.h"
#ifdef FLIGHT_HOST_TEST
extern unsigned int clock_time(void);
#else
#include "driver.h"
#endif

#define MD_BH_VALID        0x01u
#define MD_BH_ZERO         0x02u
#define MD_BH_BIAS         0x04u
#define MD_BH_HB           0x08u
#define MD_BH_EXPIRED      0x10u
#define MD_BH_READY        0x20u
#define MD_BH_IMU_GAP      0x40u
#define MD_BI_NO_VBARO     0x80u

#define MD_BM_VALID        0x01u
#define MD_BM_ARMED        0x02u
#define MD_BM_AZ           0x04u
#define MD_BM_PWM          0x08u

#define MD_TELEM_DIV       20u      /* 200 Hz / 10 Hz */
#define MD_STATS_DIV       200u     /* 200 Hz / 1 Hz */
#define MD_REF_STILL_N     100u     /* 连续静止 0.5 s 后才锁定参考姿态 */

#if !C_HEIGHT_EST_Z_DIAG
#define MD_BZ_REF_READY    0x01u
#define MD_BZ_LIVE         0x02u
#define MD_BZ_REF          0x04u
#define MD_BZ_ARMED        0x08u
#define MD_BZ_STILL        0x10u
#else
#define MD_B3_SAMPLES      0x01u
#define MD_B3_RAW_CHIP     0x02u   /* raw 保留芯片坐标有符号计数。 */
#endif

static AlphaBetaAltOut s_out;

/* 只保留 BH/BI/BM/BZ 快照需要的字段，避免复制整个 AlphaBetaAltOut。 */
typedef struct {
	u32 hb_tick;
	s32 hb_mm;
	s32 h_fused_q16;
	s32 h_out_q16;
	s32 vz_q16;
	s32 b_online_q16;
	s32 residual_mm;
	u32 dt_baro_ticks;
	u8  flags;
} MotorDiagSnap;
static MotorDiagSnap s_snap;
static VerticalAccel s_vaccel;
#if !C_HEIGHT_EST_Z_DIAG
static VerticalAccel s_vaccel_ref;
static s32 s_ref_q[4];
static u8  s_ref_ready;
static u8  s_ref_still_n;
#endif
static s32 s_prev_acc[3];
static u8  s_prev_ok;
static u8  s_still;
static u8  s_att_ready;
static u8  s_cal_ok;

static s32 s_az_sum_raw;
static s32 s_az_sum_used;
static s32 s_snap_az_raw;
static s32 s_snap_az_used;
static u8  s_az_n;
static u8  s_snap_az_n;

#if !C_HEIGHT_EST_Z_DIAG
static s32 s_az_live_sum;
static s32 s_az_ref_sum;
static s32 s_snap_az_live;
static s32 s_snap_az_ref;
static u8  s_az_live_n;
static u8  s_az_ref_n;
static u8  s_snap_az_live_n;
static u8  s_snap_az_ref_n;
#endif
static s32 s_acc_sum[3];
static s32 s_snap_acc[3];
static u8  s_acc_n;

#if C_HEIGHT_EST_Z_DIAG
/* B3：同一 IMU 样本的 raw/pre/post Z 三路 100 ms 统计。 */
static s16 s_z_raw_min;
static s16 s_z_raw_max;
static s32 s_z_raw_sum;
static s32 s_z_pre_sum;
static u8  s_z_n;
static s16 s_snap_raw_min;
static s16 s_snap_raw_mean;
static s16 s_snap_raw_max;
static s16 s_snap_pre_mean;
static s16 s_snap_post_mean;
static u8  s_snap_z_n;
#endif

#if !C_HEIGHT_EST_Z_DIAG
static s32 s_last_roll;
static s32 s_last_pitch;
static u8  s_last_still;
static u8  s_last_armed;
#endif

static u16 s_hb_n;
static u32 s_az_total;

static u32 s_snap_tick;
static u32 s_snap_seq;
static u32 s_stats_seq;
static u32 s_div;
static u32 s_stats_div;
static u16 s_snap_pwm[4];
static u8  s_snap_armed;

static u8  s_bh_pending;
static u8  s_bi_pending;
static u8  s_bm_pending;
static u8  s_bs_pending;
static u8  s_bt_pending;
static u8  s_bp_pending;
#if !C_HEIGHT_EST_Z_DIAG
static u8  s_bz_pending;
#else
static u8  s_b3_pending;
#endif

static u32 s_bp_seq;
static u32 s_bp_tick;
static s32 s_bp_raw;
static s32 s_bp_comp;
static s32 s_bp_temp;
static u32 s_bp_temp_tick;
static u8  s_bp_valid;

static u32 s_imu_max_ticks;
static u32 s_baro_max_ticks;
static u32 s_fusion_max_ticks;
static u32 s_uart_max_ticks;
static u32 s_full_max_ticks;
static u32 s_over5;
static u16 s_missed_base;
static u16 s_missed_delta;
static u8  s_have_missed;
static u32 s_tx_drop;

static char s_frame[89];

static char *md_put_str(char *p, const char *s)
{
	while (*s) *p++ = *s++;
	return p;
}

static char *md_put_u32(char *p, u32 v)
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
	while (n) *p++ = tmp[--n];
	return p;
}

static char *md_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		/* 避免 -2147483648 取反溢出。 */
		return md_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return md_put_u32(p, (u32)v);
}

static char *md_put_hex32(char *p, u32 v)
{
	static const char hex[] = "0123456789ABCDEF";
	s8 i;

	for (i = 7; i >= 0; i--) {
		*p++ = hex[(v >> (i * 4)) & 0x0Fu];
	}
	return p;
}

static s32 md_mm_to_q16(s32 mm)
{
	return (mm * 65536) / 1000;
}

static s32 md_q16_to_mm(s32 q)
{
	return (q * 1000) / 65536;
}

#if !C_HEIGHT_EST_Z_DIAG
static s32 md_az_prebias(s32 raw_q16)
{
	/* 只乘 α–β 的 AZ scale，不扣 b_fixed/b_online。 */
	return (s32)(((long long)raw_q16 * C_AB_AZ_SCALE_Q16) >> 16);
}
#endif

#if C_HEIGHT_EST_Z_DIAG
static s16 md_s16(s32 v)
{
	if (v > 32767) return 32767;
	if (v < -32768) return -32768;
	return (s16)v;
}
#endif

static u8 md_ab_flags(const AlphaBetaAltOut *o)
{
	u8 f = 0;

	if (o->valid) f |= MD_BH_VALID;
	if (o->zero_ready) f |= MD_BH_ZERO;
	if (o->bias_ready) f |= MD_BH_BIAS;
	if (o->hb_valid) f |= MD_BH_HB;
	if (o->baro_expired) f |= MD_BH_EXPIRED;
	if (o->ready) f |= MD_BH_READY;
	if (o->imu_gap) f |= MD_BH_IMU_GAP;
	return f;
}

static u32 md_ticks_to_us(u32 ticks)
{
	return ticks / (CLOCK_SYS_CLOCK_HZ / 1000000u);
}

void MotorDiag_Init(void)
{
	u8 i;

	AlphaBetaAlt_Init();
	VerticalAccel_Init(&s_vaccel);
#if !C_HEIGHT_EST_Z_DIAG
	VerticalAccel_Init(&s_vaccel_ref);
	s_ref_q[0] = 32768;
	s_ref_q[1] = 0;
	s_ref_q[2] = 0;
	s_ref_q[3] = 0;
	s_ref_ready = 0;
	s_ref_still_n = 0;
#endif
	s_out.h_fused_q16 = 0;
	s_snap.hb_tick = 0;
	s_snap.hb_mm = 0;
	s_snap.h_fused_q16 = 0;
	s_snap.h_out_q16 = 0;
	s_snap.vz_q16 = 0;
	s_snap.b_online_q16 = 0;
	s_snap.residual_mm = 0;
	s_snap.dt_baro_ticks = 0;
	s_snap.flags = 0;
	s_prev_acc[0] = 0;
	s_prev_acc[1] = 0;
	s_prev_acc[2] = 0;
	s_prev_ok = 0;
	s_still = 0;
	s_att_ready = 0;
	s_cal_ok = 0;
	s_az_sum_raw = 0;
	s_az_sum_used = 0;
	s_snap_az_raw = 0;
	s_snap_az_used = 0;
	s_az_n = 0;
	s_snap_az_n = 0;
#if !C_HEIGHT_EST_Z_DIAG
	s_az_live_sum = 0;
	s_az_ref_sum = 0;
	s_snap_az_live = 0;
	s_snap_az_ref = 0;
	s_az_live_n = 0;
	s_az_ref_n = 0;
	s_snap_az_live_n = 0;
	s_snap_az_ref_n = 0;
#endif
	s_acc_sum[0] = 0;
	s_acc_sum[1] = 0;
	s_acc_sum[2] = 0;
	s_snap_acc[0] = 0;
	s_snap_acc[1] = 0;
	s_snap_acc[2] = 0;
	s_acc_n = 0;
#if C_HEIGHT_EST_Z_DIAG
	s_z_raw_min = 0;
	s_z_raw_max = 0;
	s_z_raw_sum = 0;
	s_z_pre_sum = 0;
	s_z_n = 0;
	s_snap_raw_min = 0;
	s_snap_raw_mean = 0;
	s_snap_raw_max = 0;
	s_snap_pre_mean = 0;
	s_snap_post_mean = 0;
	s_snap_z_n = 0;
#endif
#if !C_HEIGHT_EST_Z_DIAG
	s_last_roll = 0;
	s_last_pitch = 0;
	s_last_still = 0;
	s_last_armed = 0;
#endif
	s_hb_n = 0;
	s_az_total = 0;
	s_snap_tick = 0;
	s_snap_seq = 0;
	s_stats_seq = 0;
	s_div = 0;
	s_stats_div = 0;
	for (i = 0; i < 4; i++) s_snap_pwm[i] = 0;
	s_snap_armed = 0;
	s_bh_pending = 0;
	s_bi_pending = 0;
	s_bm_pending = 0;
	s_bs_pending = 0;
	s_bt_pending = 0;
	s_bp_pending = 0;
#if !C_HEIGHT_EST_Z_DIAG
	s_bz_pending = 0;
#else
	s_b3_pending = 0;
#endif
	s_bp_seq = 0;
	s_bp_tick = 0;
	s_bp_raw = 0;
	s_bp_comp = 0;
	s_bp_temp = 0;
	s_bp_temp_tick = 0;
	s_bp_valid = 0;
	s_imu_max_ticks = 0;
	s_baro_max_ticks = 0;
	s_fusion_max_ticks = 0;
	s_uart_max_ticks = 0;
	s_full_max_ticks = 0;
	s_over5 = 0;
	s_missed_base = 0;
	s_missed_delta = 0;
	s_have_missed = 0;
	s_tx_drop = 0;
}

void MotorDiag_OnImu(u32 now, u32 tick, u32 dt_ticks,
					 const euler_q_t *q, const s32 acc_mg[3],
					 s32 pre_z_mg, s16 raw_z,
					 const s32 gyr_q10[3], u8 imu_valid, u8 att_ready,
					 u8 armed)
{
	u32 t0 = clock_time();
	u8 az_valid = 0;
#if !C_HEIGHT_EST_Z_DIAG
	u8 ref_valid = 0;
	s32 az_live_pre = 0;
	s32 az_ref_pre = 0;
#endif
	s32 az_q16 = 0;

	s_att_ready = att_ready;
#if !C_HEIGHT_EST_Z_DIAG
	s_last_armed = armed;
#endif
	if (!imu_valid) {
		s_fusion_max_ticks = clock_time() - t0;
		return;
	}

	/* 静止窗口由本模块自己维护，避免和飞控其它诊断共用状态。 */
	s_still = Euler_IsStill(acc_mg, gyr_q10, s_prev_acc, s_prev_ok);
#if !C_HEIGHT_EST_Z_DIAG
	s_last_still = s_still;
#endif
	s_prev_acc[0] = acc_mg[0];
	s_prev_acc[1] = acc_mg[1];
	s_prev_acc[2] = acc_mg[2];
	s_prev_ok = 1;

#if !C_HEIGHT_EST_Z_DIAG
	if (q) {
		s32 yaw;

		/* 参考姿态只锁定一次；之后整轮保持，不因电机/机身姿态变化更新。 */
		if (!s_ref_ready) {
			if (!armed && att_ready && s_still) {
				if (++s_ref_still_n >= MD_REF_STILL_N) {
					s_ref_q[0] = q->q[0];
					s_ref_q[1] = q->q[1];
					s_ref_q[2] = q->q[2];
					s_ref_q[3] = q->q[3];
					s_ref_ready = 1;
				}
			} else {
				s_ref_still_n = 0;
			}
		}
		Euler_GetEulerDeg100(q, &s_last_roll, &s_last_pitch, &yaw);
	}
#endif

	if (q && att_ready
		&& dt_ticks <= (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US
		&& VerticalAccel_Update(&s_vaccel, q, acc_mg, tick, tick, 1, 1)) {
		az_q16 = md_mm_to_q16(s_vaccel.az_mm_s2);
#if !C_HEIGHT_EST_Z_DIAG
		az_live_pre = md_az_prebias(az_q16);
#endif
		az_valid = 1;
		s_az_total++;
	}

#if !C_HEIGHT_EST_Z_DIAG
	/* 参考路只用于诊断，绝不送入 AlphaBetaAlt。 */
	if (s_ref_ready
		&& dt_ticks <= (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US
		&& VerticalAccel_UpdateQ(&s_vaccel_ref, s_ref_q, acc_mg,
								 tick, tick, 1, 1)) {
		az_ref_pre = md_az_prebias(md_mm_to_q16(s_vaccel_ref.az_mm_s2));
		ref_valid = 1;
	}
#endif

	AlphaBetaAlt_OnImu(now, tick, dt_ticks, az_q16, az_valid,
					   att_ready, s_still);
	AlphaBetaAlt_Get(now, &s_out);

	/* 200 Hz 样本先累积，10 Hz 发送时再取 100 ms 均值。 */
#if !C_HEIGHT_EST_Z_DIAG
	s_acc_sum[0] += acc_mg[0];
	s_acc_sum[1] += acc_mg[1];
#endif
	s_acc_sum[2] += acc_mg[2];
	s_acc_n++;

#if C_HEIGHT_EST_Z_DIAG
	/* 三路 Z 使用同一个 IMU 样本；raw 保持芯片坐标有符号计数。 */
	{
		s16 raw_chip = raw_z;
		s16 pre_z = md_s16(pre_z_mg);

		if (!s_z_n) {
			s_z_raw_min = s_z_raw_max = raw_chip;
		} else {
			if (raw_chip < s_z_raw_min) s_z_raw_min = raw_chip;
			if (raw_chip > s_z_raw_max) s_z_raw_max = raw_chip;
		}
		s_z_raw_sum += raw_chip;
		s_z_pre_sum += pre_z;
		s_z_n++;
	}
#endif

	if (az_valid) {
		s_az_sum_raw += s_out.az_raw_q16;
		s_az_sum_used += s_out.az_used_q16;
		s_az_n++;
#if !C_HEIGHT_EST_Z_DIAG
		s_az_live_sum += az_live_pre;
		s_az_live_n++;
#endif
	}
#if !C_HEIGHT_EST_Z_DIAG
	if (ref_valid) {
		s_az_ref_sum += az_ref_pre;
		s_az_ref_n++;
	}
#endif
	{
		u32 dt = clock_time() - t0;
		if (dt > s_fusion_max_ticks) s_fusion_max_ticks = dt;
	}
}

void MotorDiag_OnBaro(u32 now, u32 tick, u32 seq, s32 raw_pressure,
					  s32 pressure_01pa, s32 raw_temp, u32 temp_tick,
					  u8 valid)
{
	u32 t0 = clock_time();
	u32 prev_hb_tick = s_out.hb_tick;

	/* 保留原始/温补压力与温度，供同一 CSV 对齐 PWM 和 AZ。 */
	if (seq != s_bp_seq) {
		if (s_bp_pending) s_tx_drop++;
		s_bp_seq = seq;
		s_bp_tick = tick;
		s_bp_raw = raw_pressure;
		s_bp_comp = pressure_01pa;
		s_bp_temp = raw_temp;
		s_bp_temp_tick = temp_tick;
		s_bp_valid = valid;
		s_bp_pending = 1;
	}

	AlphaBetaAlt_OnBaro(now, tick, seq, pressure_01pa, valid, s_still);
	AlphaBetaAlt_Get(now, &s_out);
	if (valid) s_cal_ok = 1;
	/* 重复序号不会更新 hb_tick，只有新 HB 才计入统计。 */
	if (s_out.hb_valid && s_out.hb_tick != prev_hb_tick) s_hb_n++;
	{
		u32 dt = clock_time() - t0;
		if (dt > s_baro_max_ticks) s_baro_max_ticks = dt;
	}
}

static u8 md_send_bh(void)
{
	char *p;

	p = md_put_str(s_frame, "BH,");
	p = md_put_hex32(p, s_snap_tick);
	*p++ = ',';
	p = md_put_u32(p, s_snap_seq);
	*p++ = ',';
	p = md_put_s32(p, s_snap.hb_mm);
	*p++ = ',';
	p = md_put_s32(p, md_q16_to_mm(s_snap.h_fused_q16));
	*p++ = ',';
	p = md_put_s32(p, md_q16_to_mm(s_snap.h_out_q16));
	*p++ = ',';
	p = md_put_s32(p, md_q16_to_mm(s_snap.vz_q16));
	*p++ = ',';
	p = md_put_u32(p, s_snap.flags);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

static u8 md_send_bi(void)
{
	char *p;

	p = md_put_str(s_frame, "BI,");
	p = md_put_hex32(p, s_snap_tick);
	*p++ = ',';
	p = md_put_u32(p, s_snap_seq);
	*p++ = ',';
	p = md_put_hex32(p, s_snap.hb_tick);
	*p++ = ',';
	p = md_put_s32(p, 0);       /* v_baro 未提供，保留字段位置。 */
	*p++ = ',';
	p = md_put_s32(p, s_snap.b_online_q16);
	*p++ = ',';
	p = md_put_s32(p, s_snap.residual_mm);
	*p++ = ',';
	p = md_put_u32(p, s_snap.dt_baro_ticks / FLIGHT_TICKS_PER_MS);
	*p++ = ',';
	p = md_put_u32(p, (u32)(s_snap.flags | MD_BI_NO_VBARO));
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

static u8 md_send_bm(void)
{
	char *p;
	u8 flags = 0;

	if (s_snap.flags & MD_BH_VALID) flags |= MD_BM_VALID;
	if (s_snap_armed) flags |= MD_BM_ARMED;
	if (s_snap_az_n) flags |= MD_BM_AZ;
	if (s_snap_pwm[0] | s_snap_pwm[1] | s_snap_pwm[2] | s_snap_pwm[3])
		flags |= MD_BM_PWM;

	p = md_put_str(s_frame, "BM,");
	p = md_put_hex32(p, s_snap_tick);
	*p++ = ',';
	p = md_put_u32(p, s_snap_seq);
	*p++ = ',';
	p = md_put_u32(p, s_snap_pwm[0]);
	*p++ = ',';
	p = md_put_u32(p, s_snap_pwm[1]);
	*p++ = ',';
	p = md_put_u32(p, s_snap_pwm[2]);
	*p++ = ',';
	p = md_put_u32(p, s_snap_pwm[3]);
	*p++ = ',';
	p = md_put_s32(p, s_snap_az_raw);
	*p++ = ',';
	p = md_put_s32(p, s_snap_az_used);
	*p++ = ',';
	p = md_put_u32(p, s_snap_az_n);
	*p++ = ',';
	p = md_put_u32(p, flags);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

#if !C_HEIGHT_EST_Z_DIAG
static u8 md_send_bz(void)
{
	char *p;
	u8 flags = 0;

	if (s_ref_ready) flags |= MD_BZ_REF_READY;
	if (s_snap_az_live_n) flags |= MD_BZ_LIVE;
	if (s_snap_az_ref_n) flags |= MD_BZ_REF;
	if (s_snap_armed) flags |= MD_BZ_ARMED;
	if (s_last_still) flags |= MD_BZ_STILL;

	p = md_put_str(s_frame, "BZ,");
	p = md_put_hex32(p, s_snap_tick);
	*p++ = ',';
	p = md_put_u32(p, s_snap_seq);
	*p++ = ',';
	p = md_put_s32(p, s_snap_az_live);
	*p++ = ',';
	p = md_put_s32(p, s_snap_az_ref);
	*p++ = ',';
	p = md_put_s32(p, s_snap_acc[0]);
	*p++ = ',';
	p = md_put_s32(p, s_snap_acc[1]);
	*p++ = ',';
	p = md_put_s32(p, s_snap_acc[2]);
	*p++ = ',';
	p = md_put_s32(p, s_last_roll);
	*p++ = ',';
	p = md_put_s32(p, s_last_pitch);
	*p++ = ',';
	p = md_put_u32(p, s_snap_az_live_n);
	*p++ = ',';
	p = md_put_u32(p, s_snap_az_ref_n);
	*p++ = ',';
	p = md_put_u32(p, flags);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

#endif /* !C_HEIGHT_EST_Z_DIAG */

#if C_HEIGHT_EST_Z_DIAG
static u8 md_send_b3(void)
{
	char *p;
	u8 flags = MD_B3_RAW_CHIP;

	if (s_snap_z_n) flags |= MD_B3_SAMPLES;

	p = md_put_str(s_frame, "B3,");
	p = md_put_hex32(p, s_snap_tick);
	*p++ = ',';
	p = md_put_u32(p, s_snap_seq);
	*p++ = ',';
	p = md_put_u32(p, s_snap_pwm[0]);
	*p++ = ',';
	p = md_put_u32(p, s_snap_pwm[1]);
	*p++ = ',';
	p = md_put_u32(p, s_snap_pwm[2]);
	*p++ = ',';
	p = md_put_u32(p, s_snap_pwm[3]);
	*p++ = ',';
	p = md_put_s32(p, s_snap_raw_mean);
	*p++ = ',';
	p = md_put_s32(p, s_snap_pre_mean);
	*p++ = ',';
	p = md_put_s32(p, s_snap_post_mean);
	*p++ = ',';
	p = md_put_s32(p, s_snap_raw_min);
	*p++ = ',';
	p = md_put_s32(p, s_snap_raw_max);
	*p++ = ',';
	p = md_put_u32(p, s_snap_z_n);
	*p++ = ',';
	p = md_put_u32(p, flags);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

#endif /* C_HEIGHT_EST_Z_DIAG */

static u8 md_send_bp(void)
{
	char *p = md_put_str(s_frame, "BP,");
	u8 flags = 0x08u;   /* 温补压力有效；固定/实时旧高度不使用。 */

	p = md_put_hex32(p, s_bp_tick);
	*p++ = ',';
	p = md_put_u32(p, s_bp_seq);
	*p++ = ',';
	p = md_put_s32(p, s_bp_raw);
	*p++ = ',';
	p = md_put_s32(p, s_bp_temp);
	*p++ = ',';
	p = md_put_hex32(p, s_bp_temp_tick);
	*p++ = ',';
	p = md_put_s32(p, s_bp_comp);
	*p++ = ',';
	p = md_put_str(p, ",");     /* fixed_h_mm 不提供 */
	p = md_put_str(p, ",");     /* rt_h_mm 不提供 */
	if (!s_bp_valid) flags &= (u8)~0x08u;
	if (s_out.zero_ready) flags |= 0x04u;
	if (s_out.bias_ready) flags |= 0x40u;
	if (s_att_ready) flags |= 0x20u;
	if (s_out.valid) flags |= 0x80u;
	p = md_put_u32(p, flags);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

static u8 md_send_bs(void)
{
	char *p = md_put_str(s_frame, "BS,");

	p = md_put_u32(p, s_snap_tick);
	*p++ = ',';
	p = md_put_u32(p, s_stats_seq);
	*p++ = ',';
	p = md_put_u32(p, s_out.zero_n);
	*p++ = ',';
	p = md_put_u32(p, s_out.zero_ready ? 1u : 0u);
	*p++ = ',';
	p = md_put_u32(p, s_att_ready ? 1u : 0u);
	*p++ = ',';
	p = md_put_u32(p, s_out.bias_ready ? 1u : 0u);
	*p++ = ',';
	p = md_put_u32(p, s_cal_ok ? 1u : 0u);
	*p++ = ',';
	p = md_put_u32(p, s_az_total);
	*p++ = ',';
	p = md_put_u32(p, s_hb_n);
	*p++ = ',';
	p = md_put_u32(p, s_over5);
	*p++ = ',';
	p = md_put_u32(p, s_missed_delta);
	*p++ = ',';
	p = md_put_u32(p, s_tx_drop);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

static u8 md_send_bt(void)
{
	char *p = md_put_str(s_frame, "BT,");

	p = md_put_u32(p, s_snap_tick);
	*p++ = ',';
	p = md_put_u32(p, s_stats_seq);
	*p++ = ',';
	p = md_put_u32(p, md_ticks_to_us(s_imu_max_ticks));
	*p++ = ',';
	p = md_put_u32(p, md_ticks_to_us(s_baro_max_ticks));
	*p++ = ',';
	p = md_put_u32(p, md_ticks_to_us(s_fusion_max_ticks));
	*p++ = ',';
	p = md_put_u32(p, md_ticks_to_us(s_uart_max_ticks));
	*p++ = ',';
	p = md_put_u32(p, md_ticks_to_us(s_full_max_ticks));
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

static void md_try_send(void)
{
	u32 t0;
	u8 ok = 0;

	if (!uart_send_end) return;
	if (s_bh_pending) {
		t0 = clock_time();
		ok = md_send_bh();
		if (ok) s_bh_pending = 0;
	} else if (s_bi_pending) {
		t0 = clock_time();
		ok = md_send_bi();
		if (ok) s_bi_pending = 0;
	} else if (s_bm_pending) {
		t0 = clock_time();
		ok = md_send_bm();
		if (ok) s_bm_pending = 0;
#if !C_HEIGHT_EST_Z_DIAG
	} else if (s_bz_pending) {
		t0 = clock_time();
		ok = md_send_bz();
		if (ok) s_bz_pending = 0;
#else
	} else if (s_b3_pending) {
		t0 = clock_time();
		ok = md_send_b3();
		if (ok) s_b3_pending = 0;
#endif
	} else if (s_bp_pending) {
		t0 = clock_time();
		ok = md_send_bp();
		if (ok) s_bp_pending = 0;
	} else if (s_bs_pending) {
		t0 = clock_time();
		ok = md_send_bs();
		if (ok) s_bs_pending = 0;
	} else if (s_bt_pending) {
		t0 = clock_time();
		ok = md_send_bt();
		if (ok) s_bt_pending = 0;
	} else {
		return;
	}
	if (ok) {
		u32 dt = clock_time() - t0;
		if (dt > s_uart_max_ticks) s_uart_max_ticks = dt;
	}
}

void MotorDiag_Service(u32 now, u32 ctrl_entry, u16 missed,
					   const u16 pwm[4], u8 armed)
{
	u32 full = now - ctrl_entry;

	if (full > s_full_max_ticks) s_full_max_ticks = full;
	if (full > 5u * FLIGHT_TICKS_PER_MS) s_over5++;
	if (!s_have_missed) {
		s_missed_base = missed;
		s_have_missed = 1;
	}
	s_missed_delta = (u16)(missed - s_missed_base);

	s_snap_pwm[0] = pwm[0];
	s_snap_pwm[1] = pwm[1];
	s_snap_pwm[2] = pwm[2];
	s_snap_pwm[3] = pwm[3];
	s_snap_armed = armed;

	if (++s_div >= MD_TELEM_DIV) {
		s_div = 0;
		/* 上一组还没发完就进入新 10 Hz 快照，按整帧丢计入统计。 */
		if (s_bh_pending) s_tx_drop++;
		if (s_bi_pending) s_tx_drop++;
		if (s_bm_pending) s_tx_drop++;
#if !C_HEIGHT_EST_Z_DIAG
		if (s_bz_pending) s_tx_drop++;
#else
		if (s_b3_pending) s_tx_drop++;
#endif
		s_snap_tick = now;
		s_snap_seq++;
		AlphaBetaAlt_Get(now, &s_out);
		s_snap.hb_tick = s_out.hb_tick;
		s_snap.hb_mm = s_out.hb_mm;
		s_snap.h_fused_q16 = s_out.h_fused_q16;
		s_snap.h_out_q16 = s_out.h_out_q16;
		s_snap.vz_q16 = s_out.vz_q16;
		s_snap.b_online_q16 = s_out.b_online_q16;
		s_snap.residual_mm = s_out.residual_mm;
		s_snap.dt_baro_ticks = s_out.dt_baro_ticks;
		s_snap.flags = md_ab_flags(&s_out);
		s_snap_az_raw = s_az_n ? s_az_sum_raw / (s32)s_az_n : 0;
		s_snap_az_used = s_az_n ? s_az_sum_used / (s32)s_az_n : 0;
		s_snap_az_n = s_az_n;
#if !C_HEIGHT_EST_Z_DIAG
		s_snap_az_live = s_az_live_n
			? s_az_live_sum / (s32)s_az_live_n : 0;
		s_snap_az_ref = s_az_ref_n
			? s_az_ref_sum / (s32)s_az_ref_n : 0;
		s_snap_az_live_n = s_az_live_n;
		s_snap_az_ref_n = s_az_ref_n;
		s_snap_acc[0] = s_acc_n ? s_acc_sum[0] / (s32)s_acc_n : 0;
		s_snap_acc[1] = s_acc_n ? s_acc_sum[1] / (s32)s_acc_n : 0;
#endif
		s_snap_acc[2] = s_acc_n ? s_acc_sum[2] / (s32)s_acc_n : 0;
#if C_HEIGHT_EST_Z_DIAG
		s_snap_raw_min = s_z_raw_min;
		s_snap_raw_max = s_z_raw_max;
		s_snap_raw_mean = s_z_n
			? md_s16(s_z_raw_sum / (s32)s_z_n) : 0;
		s_snap_pre_mean = s_z_n
			? md_s16(s_z_pre_sum / (s32)s_z_n) : 0;
		s_snap_post_mean = s_z_n
			? md_s16(s_acc_sum[2] / (s32)s_z_n) : 0;
		s_snap_z_n = s_z_n;
#endif
		s_az_sum_raw = 0;
		s_az_sum_used = 0;
		s_az_n = 0;
#if !C_HEIGHT_EST_Z_DIAG
		s_az_live_sum = 0;
		s_az_ref_sum = 0;
		s_az_live_n = 0;
		s_az_ref_n = 0;
		s_acc_sum[0] = 0;
		s_acc_sum[1] = 0;
#endif
		s_acc_sum[2] = 0;
		s_acc_n = 0;
#if C_HEIGHT_EST_Z_DIAG
		s_z_raw_sum = 0;
		s_z_pre_sum = 0;
		s_z_n = 0;
#endif
		s_bh_pending = 1;
		s_bi_pending = 1;
		s_bm_pending = 1;
#if !C_HEIGHT_EST_Z_DIAG
		s_bz_pending = 1;
#else
		s_b3_pending = 1;
#endif
	}
	if (++s_stats_div >= MD_STATS_DIV) {
		s_stats_div = 0;
		if (s_bs_pending) s_tx_drop++;
		if (s_bt_pending) s_tx_drop++;
		s_stats_seq++;
		s_bs_pending = 1;
		s_bt_pending = 1;
	}
	md_try_send();
}

#endif /* C_HEIGHT_EST_MOTOR_DIAG */
