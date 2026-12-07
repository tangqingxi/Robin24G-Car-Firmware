#include "FlightLoop.h"
#include <string.h>
#include "FlightConfig.h"
#if C_BARO_RATE_DIAG
#include "BaroRateDiag.h"
#endif
#if C_BARO64_EST_DIAG || C_BARO64_K3_ANY
#include "Baro64Est.h"
#endif
#if C_BARO64_K3_ANY
#include "Baro200Est.h"
#endif
#if C_BARO64_MOTOR_DIAG
#include "BaroMotorDiag.h"
#endif
#if C_BARO64_BHL_DIAG || C_BARO64_BHL200_DIAG
#include "BaroBhlDiag.h"
#endif
#if C_BARO64_K3_ANY
#include "K3Hold.h"
// K3 候选的控制状态与按键沿锁存；与旧 VF 定高路径互斥。
static K3Hold s_k3_hold;
static u8 s_k3_key_press;
#endif
#if C_HEIGHT_EST_MOTOR_DIAG
#include "MotorDiag.h"
static u32 s_motor_entry;
#endif
#include "FlightTiming.h"
#include "RcInput.h"
#include "AttitudeControl.h"
#include "RateControl.h"
#include "FlightSafety.h"
#include "MotorMixer.h"
#include "GroundDiag.h"
#include "UserEuler.h"
#include "my_t3488.h"
#include "ImuMeasure.h"
#include "AttitudeEstimate.h"
#ifdef FLIGHT_STARTUP_TEST
static u8 s_replay_att_updated;
#endif
#if C_FLIGHT_BARO_EN
#include "BaroMeasure.h"
#endif
#if C_AZ_HB_DIAG
#include "BaroAltitude.h"
#include "VerticalAccel.h"
#include "AzHbLog.h"
#endif
#if defined(C_VERTICAL_FILTER_LINK_CHECK) && C_VERTICAL_FILTER_LINK_CHECK
#include "VerticalFilter.h"
static VerticalFilter s_vf_link;
static void flight_vf_link_check(void)
{
	// 仅供 TC32 诊断链接：明确引用滤波模块及其 64 位乘除辅助函数。
	VerticalFilter_Init(&s_vf_link, 0);
	(void)VerticalFilter_Az(&s_vf_link, 65536, 0u);
	(void)VerticalFilter_Az(&s_vf_link, 65536, 120000u);
	(void)VerticalFilter_Hb(&s_vf_link, 0, 1u, 60000u);
}
#endif

#if C_STATE_STATS
#include "StateStats.h"
#endif
#if C_ALT_CURVE_UART
#include "AltCurveLog.h"
#endif
#if C_AUTO_ALT
#include "AutoAlt.h"
#endif
#if C_TWO_STAGE_DIAG
#if !C_FLIGHT_BARO_EN || !C_VERTICAL_FILTER_DIAG \
	|| (!C_K3_DIAG && !C_AUTO_ALT) || C_AZ_HB_DIAG
#error C_TWO_STAGE_DIAG requires the K3 and vertical filter barometer diagnostic path
#endif
#include "TwoStage.h"
#endif
#if C_K3_DIAG
#include "K3Baro.h"
#endif
#if C_K3_DIAG
#include "K3Diag.h"
#endif
#if C_AZ_SAMPLE_IMAGE
#include "AzSample.h"
#include "UserPwm.h"
static s32 s_azs_raw_z;
static s32 s_azs_pre[3];
static s32 s_azs_post[3];
static s32 s_azs_q[4];
static u8 s_azs_valid;
static s32 s_azs_prev[3];
static u8 s_azs_prev_ok;
#endif
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
#include "VerticalFilter.h"
#include "VerticalAccel.h"
#include "BaroAltitude.h"
#include "UserUart.h"
#include "VfLogFormat.h"
#include "PwmTicks.h"
#include "VfLogPolicy.h"
#include "AltHold.h"
#if C_AZ_SAMPLE_IMAGE
#include "AzSample.h"
#endif
#include "AzDiag.h"
#include "UserPwm.h"
#include "AltHold.h"
#if C_AZ_SAMPLE_IMAGE
#include "AzSample.h"
#endif
#include "AzDiag.h"
#include "UserPwm.h"

// 回放选出的 1 Hz tau_s=2 s 增益。
// T=0.125 s、tau_s=2 s 的 8 Hz 增益。
#define VF_DIAG_KH_Q16 14497
#define VF_DIAG_KV_Q16 3619
#ifndef C_VF_SERIAL_LOG
#define C_VF_SERIAL_LOG 0
#endif
#ifndef C_VF_SERIAL_LOG
#define C_VF_SERIAL_LOG 0
#endif

#if !C_TWO_STAGE_DIAG
static VerticalFilter s_vf_run;
#endif
static VerticalFilter s_vf_fixed;
static VerticalAccel s_vf_vaccel;
static BaroAltitude s_vf_alt;
static u8 s_vf_hb_ready;
static u8 s_vf_bias_ready;
static s32 s_vf_bias_sum_q16;
static u32 s_vf_bias_n;
static u32 s_vf_bias_ticks;
static s32 s_vf_bias_q16;
static s32 s_vf_prev_acc[3];
static u8 s_vf_prev_ok;
static u32 s_vf_ctrl_entry;
static u32 s_vf_entry_late;
static u32 s_vf_pwm_end;
static u32 s_vf_baro_ticks;
static u8 s_vf_baro_step;
static u32 s_vf_filter_ticks;
static u32 s_vf_hb_ticks;
static u32 s_vf_log_ticks;
static u32 s_vf_tick_flags;
static u32 s_vf_missed_start;
static u8 s_alt_hold_key_press;
#if !C_AUTO_ALT
static AltHold s_alt_hold;
#endif
static u8 s_estop_seen;
static u8 s_estop_pending;
static s32 s_az_raw_z;
static s32 s_az_pre_z;
static s32 s_az_post_z;
static s32 s_az_debias;
static u8 s_az_valid_tick;
#if !C_AUTO_ALT
static volatile struct __attribute__((aligned(4))) {
	u32 magic;
	u8 mode;
	u8 exit_reason;
	u8 reject_reason;
	u8 reserved;
	s32 target_h_q16;
	s32 trim;
	s32 last_h_q16;
	s32 last_vz_q16;
	u32 key_count;
	u32 enter_count;
	u32 exit_count;
	u32 reject_count;
} g_alt_hold_diag;
#endif
#if C_VF_SERIAL_LOG
static char s_vf_log_buf[148];
typedef struct {
	u8 pending;
	u8 valid;
	u32 tick;
	u32 seq;
	s32 hb_mm;
	s32 h_q16;
	s32 vz_q16;
	s32 az_q16;
	s32 bias_q16;
	s32 raw_pressure;
	s32 comp_pressure;
	s32 raw_temp;
	u32 temp_tick;
	u32 not_ready;
	u32 read_fail;
	u32 defer_count;
	u8 ready;
} VfLogSnap;
static VfLogSnap s_vf_hb_snap;
static VfLogSnap s_vf_vf_snap;
static u32 s_vf_log_div;
static u32 s_vf_log_last_seq;
static u8 s_vf_log_header;

// BDT 只读诊断块：固定向量、实时状态和耗时。
#endif // C_VF_SERIAL_LOG

volatile struct __attribute__((aligned(4))) {
	u32 magic;
	s32 kh_q16;
	s32 kv_q16;
	s32 fixed_pos_h_q16;
	s32 fixed_pos_vz_q16;
	s32 fixed_neg_h_q16;
	s32 fixed_neg_vz_q16;
	s32 fixed_hb_h_q16;
	s32 fixed_hb_vz_q16;
	s32 live_h_q16;
	s32 live_vz_q16;
	s32 az_raw_q16;
	s32 az_bias_q16;
	s32 az_used_q16;
	u32 bias_ready;
	u32 bias_samples;
	u32 bias_ticks;
	u32 init_hb_seq;
	u32 az_max_ticks;
	u32 hb_max_ticks;
	u32 full_max_ticks;
	u32 remain_min_ticks;
	u32 missed_ticks;
	u32 az_count;
	u32 hb_count;
	u32 flags;
	u32 full_sum_ticks;
	u32 ctrl_count;
	u32 log_tx_drop;
	u32 log_hb_drop;
	u32 log_vf_count;
	u32 over5ms_count;
	u32 hb_tx_ok;
	u32 hb_queue_drop;
	u32 hb_tx_fail;
	u32 vf_tx_ok;
	u32 vf_queue_drop;
	u32 vf_tx_fail;
	u32 log_format_drop;
} g_vf_diag;

// 首次超时和最慢一拍的现场快照；总时长/tick 为 24 MHz tick，
// 分段耗时以微秒保存，避免占用过多 RAM。
volatile struct __attribute__((aligned(4))) {
	u32 magic;
	u32 first_tick;
	u32 first_total;
	u16 first_late_us;
	u16 first_pwm_us;
	u16 first_baro_us;
	u16 first_filter_us;
	u16 first_log_us;
	u16 first_flags;
	u16 first_hb_us;
	u32 slow_tick;
	u32 slow_total;
	u16 slow_late_us;
	u16 slow_pwm_us;
	u16 slow_baro_us;
	u16 slow_filter_us;
	u16 slow_log_us;
	u16 slow_flags;
	u16 slow_hb_us;
} g_vf_timeout;

// 毫米/毫米每秒平方按 65536/1000 四舍五入成 Q16 SI。
static s32 flight_mm_to_q16(s32 v)
{
	s32 whole = v / 1000;
	s32 frac = v % 1000;
	s32 q;

	// 先拆整数和余数，避免 v*65536 的中间值溢出。
	if (frac >= 0) {
		q = (frac * 65536 + 500) / 1000;
	} else {
		q = (frac * 65536 - 500) / 1000;
	}
	return whole * 65536 + q;
}

static char *vf_log_put_u32(char *p, u32 v)
{
	char tmp[10];
	int n = 0;

	do {
		tmp[n++] = (char)('0' + v % 10u);
		v /= 10u;
	} while (v && n < 10);
	while (n) *p++ = tmp[--n];
	return p;
}

static char *vf_log_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return vf_log_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return vf_log_put_u32(p, (u32)v);
}

#if C_VF_SERIAL_LOG
static u8 vf_log_build(const VfLogSnap *s, const char *kind)
{
	return VfLog_Format(s_vf_log_buf, sizeof(s_vf_log_buf), kind,
						s->tick, s->seq, s->hb_mm, s->h_q16, s->vz_q16,
						s->az_q16, s->bias_q16, s->ready, s->valid,
						s->raw_pressure, s->comp_pressure, s->raw_temp,
						s->temp_tick, s->not_ready, s->read_fail,
						s->defer_count);
}

static void vf_log_header_once(void)
{
	u8 n;

	if (s_vf_log_header) return;
	n = VfLog_FormatHeader(s_vf_log_buf, sizeof(s_vf_log_buf));
	if (!n) {
		g_vf_diag.log_format_drop++;
		return;
	}
	if (UartTrySend((unsigned char *)s_vf_log_buf, n)) {
		s_vf_log_header = 1;
	}
}

static void vf_log_service(u32 now, u32 next_tick)
{
	VfLogSnap *s;
	const char *kind;
	u8 len;

	if (!s_vf_hb_snap.pending && !s_vf_vf_snap.pending) return;
	// 串口忙或余量不足时完全不格式化，保留原始快照。
	if (!uart_send_end) return;
	if (!VfLogHasBudget(now, next_tick)) return; // 余量不足，保留快照
	if (!s_vf_log_header) {
		vf_log_header_once();
		return;
	}
	if (s_vf_hb_snap.pending) {
		s = &s_vf_hb_snap;
		kind = "HBV";
	} else {
		s = &s_vf_vf_snap;
		kind = "VF";
	}
	len = vf_log_build(s, kind);
	if (!len) {
		g_vf_diag.log_format_drop++;
		s->pending = 0;
		return;
	}
	if (UartTrySend((unsigned char *)s_vf_log_buf, len)) {
		if (s == &s_vf_hb_snap) g_vf_diag.hb_tx_ok++;
		else g_vf_diag.vf_tx_ok++;
		s->pending = 0;
	} else {
		if (s == &s_vf_hb_snap) g_vf_diag.hb_tx_fail++;
		else g_vf_diag.vf_tx_fail++;
		g_vf_diag.log_tx_drop++;
	}
}

static void vf_log_queue(const char *kind, u32 tick, u32 seq, s32 hb_mm,
						 s32 h_q16, s32 vz_q16, s32 az_q16, u8 valid)
{
	VfLogSnap *s = (kind[0] == 'H') ? &s_vf_hb_snap : &s_vf_vf_snap;

	if (s->pending) {
		if (kind[0] == 'H') g_vf_diag.hb_queue_drop++;
		else g_vf_diag.vf_queue_drop++;
	}
	s->tick = tick;
	s->seq = seq;
	s->hb_mm = hb_mm;
	s->h_q16 = h_q16;
	s->vz_q16 = vz_q16;
	s->az_q16 = az_q16;
	s->bias_q16 = s_vf_bias_q16;
	s->ready = s_vf_bias_ready;
	s->valid = valid;
	s->pending = 1;
}

static void vf_log_hb(s32 hb_q16, u32 seq, u32 tick,
					  const BaroMeasureSample *sample)
{
	if (s_vf_log_last_seq && seq > s_vf_log_last_seq + 1) {
		g_vf_diag.log_hb_drop += seq - s_vf_log_last_seq - 1;
	}
	s_vf_log_last_seq = seq;
	vf_log_queue("HBV", tick, seq, s_vf_alt.hb_mm,
				 g_vf_diag.live_h_q16, g_vf_diag.live_vz_q16,
				 g_vf_diag.az_used_q16, s_vf_hb_ready);
	s_vf_hb_snap.raw_pressure = sample->raw_pressure;
	s_vf_hb_snap.comp_pressure = sample->pressure_01pa;
	s_vf_hb_snap.raw_temp = sample->raw_temp;
	s_vf_hb_snap.temp_tick = sample->temp_tick;
	s_vf_hb_snap.not_ready = BaroMeasure_GetNotReadyCount();
	s_vf_hb_snap.read_fail = BaroMeasure_GetReadFailCount();
	s_vf_hb_snap.defer_count = BaroMeasure_GetDeferCount();
}

static void vf_log_vf_10hz(u32 tick)
{
	if (++s_vf_log_div < 20u) return; // 200 Hz / 20 = 10 Hz
	s_vf_log_div = 0;
	vf_log_queue("VF", tick, g_vf_diag.az_count,
				 s_vf_alt.hb_mm, g_vf_diag.live_h_q16, g_vf_diag.live_vz_q16,
				 g_vf_diag.az_used_q16,
				 (s_vf_hb_ready && s_vf_bias_ready));
	g_vf_diag.log_vf_count++;
}

#endif // C_VF_SERIAL_LOG

static void flight_vf_fixed_test(void)
{
	VerticalFilter f;
	s32 q20 = 20 * 65536;

	VerticalFilter_InitGains(&f, 0, VF_DIAG_KH_Q16, VF_DIAG_KV_Q16);
	(void)VerticalFilter_Az(&f, q20, 0u);
	(void)VerticalFilter_Az(&f, q20, 120000u);
	(void)VerticalFilter_Az(&f, q20, 240000u);
	g_vf_diag.fixed_pos_h_q16 = f.h_q16;
	g_vf_diag.fixed_pos_vz_q16 = f.vz_q16;

	VerticalFilter_InitGains(&f, 0, VF_DIAG_KH_Q16, VF_DIAG_KV_Q16);
	(void)VerticalFilter_Az(&f, -q20, 0u);
	(void)VerticalFilter_Az(&f, -q20, 120000u);
	(void)VerticalFilter_Az(&f, -q20, 240000u);
	g_vf_diag.fixed_neg_h_q16 = f.h_q16;
	g_vf_diag.fixed_neg_vz_q16 = f.vz_q16;

	VerticalFilter_InitGains(&f, 0, VF_DIAG_KH_Q16, VF_DIAG_KV_Q16);
	(void)VerticalFilter_Hb(&f, 6553, 1u, 60000u);
	g_vf_diag.fixed_hb_h_q16 = f.h_q16;
	g_vf_diag.fixed_hb_vz_q16 = f.vz_q16;
}

static void flight_vf_diag_init(void)
{
#if !C_TWO_STAGE_DIAG
	VerticalFilter_InitGains(&s_vf_run, 0, VF_DIAG_KH_Q16, VF_DIAG_KV_Q16);
#endif
	VerticalAccel_Init(&s_vf_vaccel);
	BaroAltitude_Init(&s_vf_alt);
	s_vf_hb_ready = 0;
	s_vf_bias_ready = 0;
	s_vf_bias_sum_q16 = 0;
	s_vf_bias_n = 0;
	s_vf_bias_ticks = 0;
	s_vf_bias_q16 = 0;
	s_vf_prev_ok = 0;
	s_vf_prev_acc[0] = 0;
	s_vf_prev_acc[1] = 0;
	s_vf_prev_acc[2] = 0;
	s_vf_missed_start = 0;
#if !C_AUTO_ALT
	AltHold_Init(&s_alt_hold);
#endif
#if !C_STATE_STATS && !C_K3_DIAG && !C_AUTO_ALT
	AzDiag_Init();
#endif
	s_estop_seen = 0;
	s_estop_pending = 0;
#if !C_AUTO_ALT
	g_alt_hold_diag.magic = 0x41484C44u; // "AHLD"
	g_alt_hold_diag.mode = ALT_HOLD_OFF;
	g_alt_hold_diag.exit_reason = ALT_HOLD_EXIT_NONE;
	g_alt_hold_diag.reject_reason = 0;
	g_alt_hold_diag.target_h_q16 = 0;
	g_alt_hold_diag.trim = 0;
	g_alt_hold_diag.last_h_q16 = 0;
	g_alt_hold_diag.last_vz_q16 = 0;
	g_alt_hold_diag.key_count = 0;
	g_alt_hold_diag.enter_count = 0;
	g_alt_hold_diag.exit_count = 0;
	g_alt_hold_diag.reject_count = 0;
#endif
	s_alt_hold_key_press = 0;
	g_vf_diag.magic = 0x56464447u; // "VFDG"
	g_vf_diag.kh_q16 = VF_DIAG_KH_Q16;
	g_vf_diag.kv_q16 = VF_DIAG_KV_Q16;
	g_vf_diag.live_h_q16 = 0;
	g_vf_diag.live_vz_q16 = 0;
	g_vf_diag.az_raw_q16 = 0;
	g_vf_diag.az_bias_q16 = 0;
	g_vf_diag.az_used_q16 = 0;
	g_vf_diag.bias_ready = 0;
	g_vf_diag.bias_samples = 0;
	g_vf_diag.bias_ticks = 0;
	g_vf_diag.init_hb_seq = 0;
	g_vf_diag.az_max_ticks = 0;
	g_vf_diag.hb_max_ticks = 0;
	g_vf_diag.full_max_ticks = 0;
	g_vf_diag.remain_min_ticks = 0xFFFFFFFFu;
	g_vf_diag.missed_ticks = 0;
	g_vf_diag.az_count = 0;
	g_vf_diag.hb_count = 0;
	g_vf_diag.flags = 0;
	g_vf_timeout.magic = 0x54494D4Fu; // "TIMO"
	g_vf_timeout.first_total = 0;
	g_vf_timeout.slow_total = 0;
	g_vf_timeout.first_flags = 0;
	g_vf_timeout.slow_flags = 0;
	g_vf_diag.full_sum_ticks = 0;
	g_vf_diag.ctrl_count = 0;
	g_vf_diag.log_tx_drop = 0;
	g_vf_diag.log_hb_drop = 0;
	g_vf_diag.log_vf_count = 0;
	g_vf_diag.over5ms_count = 0;
	g_vf_diag.hb_tx_ok = 0;
	g_vf_diag.hb_queue_drop = 0;
	g_vf_diag.hb_tx_fail = 0;
	g_vf_diag.vf_tx_ok = 0;
	g_vf_diag.vf_queue_drop = 0;
	g_vf_diag.vf_tx_fail = 0;
	g_vf_diag.log_format_drop = 0;
#if C_VF_SERIAL_LOG
	s_vf_hb_snap.pending = 0;
	s_vf_vf_snap.pending = 0;
	s_vf_log_div = 0;
	s_vf_log_last_seq = 0;
	s_vf_log_header = 0;
#endif
	flight_vf_fixed_test();
}

static void flight_vf_diag_az(s32 az_q16, u32 tick,
							  const s32 acc_mg[3], const s32 gyr_q10[3],
							  u32 dt_ticks, s32 manual_throttle)
{
	u32 t0;
	u32 dt;
	u8 still;

	g_vf_diag.az_raw_q16 = az_q16;
	still = Euler_IsStill(acc_mg, gyr_q10, s_vf_prev_acc, s_vf_prev_ok);
	s_vf_prev_acc[0] = acc_mg[0];
	s_vf_prev_acc[1] = acc_mg[1];
	s_vf_prev_acc[2] = acc_mg[2];
	s_vf_prev_ok = 1;

	if (!s_vf_bias_ready) {
		if (!still) {
			s_vf_bias_sum_q16 = 0;
			s_vf_bias_n = 0;
			s_vf_bias_ticks = 0;
		} else {
			s_vf_bias_sum_q16 += az_q16;
			s_vf_bias_n++;
			s_vf_bias_ticks += dt_ticks;
			if (s_vf_bias_ticks >= 5u * 24000000u
				&& s_vf_bias_n > 0) {
				s_vf_bias_q16 = s_vf_bias_sum_q16 / (s32)s_vf_bias_n;
				s_vf_bias_ready = 1;
				g_vf_diag.bias_ready = 1;
				g_vf_diag.bias_samples = s_vf_bias_n;
				g_vf_diag.bias_ticks = s_vf_bias_ticks;
				g_vf_diag.az_bias_q16 = s_vf_bias_q16;
			}
		}
		return;
	}

	g_vf_diag.az_bias_q16 = s_vf_bias_q16;
	g_vf_diag.az_used_q16 = az_q16 - s_vf_bias_q16;
	t0 = clock_time();
#if C_TWO_STAGE_DIAG
	TwoStage_Az(g_vf_diag.az_used_q16, tick, (u16)MotorMixer_Thrust(manual_throttle),
				(LFmotDuty | LBmotDuty | RBmotDuty | RFmotDuty) ? 1u : 0u);
#else
	(void)manual_throttle;
	(void)VerticalFilter_Az(&s_vf_run, g_vf_diag.az_used_q16, tick);
#endif
	dt = clock_time() - t0;
	s_vf_filter_ticks = dt;
	if (dt > g_vf_diag.az_max_ticks) g_vf_diag.az_max_ticks = dt;
#if C_TWO_STAGE_DIAG
	g_vf_diag.live_h_q16 = g_two_stage.h_q16;
	g_vf_diag.live_vz_q16 = g_two_stage.vz_q16;
#else
	g_vf_diag.live_h_q16 = s_vf_run.h_q16;
	g_vf_diag.live_vz_q16 = s_vf_run.vz_q16;
#endif
	g_vf_diag.az_count++;
}

static void flight_vf_diag_hb(s32 hb_mm, u32 seq, u32 tick,
							  const BaroMeasureSample *sample)
{
	u32 t0;
	u32 dt;
	s32 hb_q16;

#if C_TWO_STAGE_DIAG
	// 两级校正和本次气压斜率计算一起计入气压校正段。
	t0 = clock_time();
	hb_q16 = flight_mm_to_q16(hb_mm);
	K3Baro_Add(hb_mm, tick, seq);
	TwoStage_Hb(hb_q16, seq, tick);
	dt = clock_time() - t0;
	s_vf_hb_ticks = dt;
	if (dt > g_vf_diag.hb_max_ticks) g_vf_diag.hb_max_ticks = dt;
	s_vf_tick_flags |= 4u;
	g_vf_diag.live_h_q16 = g_two_stage.h_q16;
	g_vf_diag.live_vz_q16 = g_two_stage.vz_q16;
#else
	hb_q16 = flight_mm_to_q16(hb_mm);
	if (!s_vf_hb_ready) {
		// 第一条有效 HB 只初始化高度，vz=0。
		VerticalFilter_InitGains(&s_vf_run, hb_q16,
								 VF_DIAG_KH_Q16, VF_DIAG_KV_Q16);
		s_vf_run.last_hb_seq = seq;
		s_vf_run.have_hb = 1;
	} else {
		t0 = clock_time();
		(void)VerticalFilter_Hb(&s_vf_run, hb_q16, seq, tick);
		s_vf_tick_flags |= 4u; // 气压高度修正
		dt = clock_time() - t0;
		s_vf_hb_ticks = dt;
		if (dt > g_vf_diag.hb_max_ticks) g_vf_diag.hb_max_ticks = dt;
	}
	g_vf_diag.live_h_q16 = s_vf_run.h_q16;
	g_vf_diag.live_vz_q16 = s_vf_run.vz_q16;
#endif
	if (!s_vf_hb_ready) {
		s_vf_hb_ready = 1;
		g_vf_diag.init_hb_seq = seq;
		g_vf_diag.flags |= 1u;
	}
	g_vf_diag.hb_count++;
#if C_VF_SERIAL_LOG
	vf_log_hb(hb_q16, seq, tick, sample);
#endif
}
#endif

// 当前实飞基线：200 Hz / 5 ms 调度 FlightLoop_Process。
// 每拍顺序：RcInput 超时 → PreSampleSafety 先清四路 PWM
// → IMU 读取 → 姿态 → 外环/内环 → 故障判定 → 混控 → FlightSafety 输出。
// 正常镜像无板载日志；GroundDiag 仅由 C_GROUND_UART_DIAG=1 的构建启用。


// TC32 使用 -fpack-struct；这里逐个把跨模块指针/32 位成员对齐到 4 字节，
// 不能只给 s_fl 整体加 aligned(4)（基址对齐不能修复成员偏移）。
typedef struct __attribute__((aligned(4))) {
	RcInput rc __attribute__((aligned(4)));
	AttitudeControl attc __attribute__((aligned(4)));
	RateControl ratec __attribute__((aligned(4)));
	FlightSafety safety __attribute__((aligned(4)));

	AttitudeEstimate attitude __attribute__((aligned(4)));
	ImuMeasure imu __attribute__((aligned(4)));
	s32 rate[3] __attribute__((aligned(4)));
	u32 next_tick __attribute__((aligned(4)));
	u32 retry_tick __attribute__((aligned(4)));
	u32 last_actual __attribute__((aligned(4)));
	u16 max_gap_ms;
	u16 missed_ticks;
	u8 stats_init;
	u8 inited;
} FlightLoopState;

static FlightLoopState s_fl;

#if C_FLIGHT_TIMING_DIAG
volatile FlightTiming g_flight_timing;
#endif

#if C_AZ_HB_DIAG
volatile struct __attribute__((aligned(4))) {
	u32 magic;
	u32 az_updates;
	u32 az_valid;
	u32 az_invalid;
	u32 az_dropped;
	u32 az_tick;
	u32 az_mm_s2;
	u32 hb_updates;
	u32 hb_valid;
	u32 hb_invalid;
	u32 hb_tick;
	u32 hb_mm;
	u32 hb_seq;
	u32 hb_seen_seq;
	u32 hb_dropped;
	u32 hb_zero_ready;
	u32 pwm_max_ticks;
	u32 full_max_ticks;
	u32 remain_min_ticks;
	u32 missed_ticks;
	u32 missed_start;
	u32 uart_drop;
	u32 az_log_drop;
	u32 hb_log_drop;
	u32 st_log_drop;
} g_az_hb_diag;
static VerticalAccel s_vaccel;
static BaroAltitude s_baro_alt;
static u32 s_ctrl_entry;
static u32 s_remain_min;
#endif

#if C_FLIGHT_BARO_EN
// 仅供 BDT 从 RAM 观察，8 个小端 32 位字。控制循环持续刷新。
static volatile struct __attribute__((aligned(4))) {
	u32 magic;
	u32 current_tick;
	u32 samples;
	u32 sample_tick;
	s32 pressure_01pa;
	u32 max_measurement_us;
	u32 max_control_gap_ms;
	u32 missed_control_ticks;
} s_flight_baro_diag;

static BaroMeasureSample s_pending_hb;
static u8 s_pending_hb_valid;
static u32 s_last_queued_seq;

static void flight_baro_step(void)
{
	u32 now = clock_time();
	BaroMeasureSample sample;

	// 温补在 BaroMeasure 内完成；HB 修正延后到下一控制拍，各自检查剩余预算。
	if (s_pending_hb_valid) {
		if ((s32)(s_fl.next_tick - now) < (s32)(1000u * FLIGHT_TICKS_PER_US)) {
			return;
		}
		sample = s_pending_hb;
		s_pending_hb_valid = 0;
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG && !C_AZ_HB_DIAG
		if (BaroAltitude_Update(&s_vf_alt, &sample, now, 1)) {
			flight_vf_diag_hb(s_vf_alt.hb_mm,
							  sample.sequence, sample.tick, &sample);
#if C_K3_DIAG && !C_TWO_STAGE_DIAG
			K3Baro_Add(s_vf_alt.hb_mm, sample.tick, sample.sequence);
#endif
		}
#endif
	}

	if (BaroMeasure_Service(now, s_fl.next_tick)) {
		u32 elapsed = (u32)(clock_time() - now) / FLIGHT_TICKS_PER_US;

		if (elapsed > s_flight_baro_diag.max_measurement_us) {
			s_flight_baro_diag.max_measurement_us = elapsed;
		}
		if (BaroMeasure_GetSample(now, &sample)) {
			s_flight_baro_diag.sample_tick = sample.tick;
			s_flight_baro_diag.pressure_01pa = sample.pressure_01pa;
			s_flight_baro_diag.samples = sample.sequence;
#if C_BARO_RATE_DIAG
			BaroRateDiag_OnSample(clock_time(), &sample);
#endif
#if C_BARO64_EST_DIAG || C_BARO64_K3_ANY
			Baro64Est_OnSample(clock_time(), &sample);
#endif
#if C_BARO64_K3_ANY
			{
				s32 hb_q16;

				// K3 反馈只取同一 B6 零点的未滤波 HB；高度/垂速在 200 Hz 估计器里。
				Baro64Est_GetQ16(&hb_q16, NULL, NULL);
				Baro200Est_OnSample(sample.tick, sample.sequence, hb_q16,
									Baro64Est_GetFlags());
			}
#endif
#if C_BARO64_BHL_DIAG || C_BARO64_BHL200_DIAG
			{
				s32 hb_q16;

				// 与 B6 同源的未滤波 HB；BHL 三路低通只走 UART。
				Baro64Est_GetQ16(&hb_q16, NULL, NULL);
				BaroBhlDiag_OnSample(
					sample.tick, sample.sequence, sample.pressure_01pa,
					hb_q16, Baro64Est_GetFlags());
			}
#endif
#if C_BARO64_MOTOR_DIAG
			{
				s32 hb_q16;
				s32 h_q16;
				s32 vz_q16;

				// 在 B6 估计器更新后取同一拍值，保证 PM 帧和 B6 同源。
				Baro64Est_GetQ16(&hb_q16, &h_q16, &vz_q16);
				BaroMotorDiag_OnSample(
					sample.tick, sample.sequence, sample.pressure_01pa,
					Baro64Est_Q16ToMM(hb_q16),
					Baro64Est_Q16ToMM(h_q16),
					Baro64Est_Q16ToMM(vz_q16),
					Baro64Est_GetFlags());
			}
#endif
#if C_HEIGHT_EST_MOTOR_DIAG
			// 同一个温补压力样本直接送诊断估计器，避免再读一次 LPC2623。
			MotorDiag_OnBaro(clock_time(), sample.tick, sample.sequence,
							 sample.raw_pressure, sample.pressure_01pa,
							 sample.raw_temp, sample.temp_tick, 1);
#endif
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG && !C_AZ_HB_DIAG
			// 只入队，不在同一拍执行 HB 修正。
			if (sample.sequence != s_last_queued_seq) {
				s_last_queued_seq = sample.sequence;
				s_pending_hb = sample;
				s_pending_hb_valid = 1;
			}
#endif
#if C_AZ_HB_DIAG
			if (sample.sequence != g_az_hb_diag.hb_seen_seq) {
				if (g_az_hb_diag.hb_seen_seq
					&& sample.sequence > g_az_hb_diag.hb_seen_seq + 1) {
					g_az_hb_diag.hb_dropped +=
						sample.sequence - g_az_hb_diag.hb_seen_seq - 1;
				}
				g_az_hb_diag.hb_seen_seq = sample.sequence;
				g_az_hb_diag.hb_updates++;
				if (BaroAltitude_Update(&s_baro_alt, &sample, now, 1)) {
					g_az_hb_diag.hb_valid = 1;
					g_az_hb_diag.hb_tick = sample.tick;
					g_az_hb_diag.hb_mm = s_baro_alt.hb_mm;
					g_az_hb_diag.hb_seq = sample.sequence;
					g_az_hb_diag.hb_zero_ready = s_baro_alt.zero_ready;
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
					flight_vf_diag_hb(s_baro_alt.hb_mm,
									  sample.sequence, sample.tick, &sample);
#endif
					AzHbLog_Hb(sample.tick, sample.sequence,
							   s_baro_alt.hb_mm, 1,
							   s_baro_alt.zero_ready);
				} else {
					g_az_hb_diag.hb_valid = 0;
					g_az_hb_diag.hb_invalid++;
					g_az_hb_diag.hb_zero_ready = s_baro_alt.zero_ready;
					AzHbLog_Hb(sample.tick, sample.sequence,
							   0, 0, s_baro_alt.zero_ready);
				}
			}
#endif
		}
	}
#if C_AZ_HB_DIAG
	if (g_az_hb_diag.hb_valid
		&& (u32)(now - g_az_hb_diag.hb_tick) > (u32)C_BARO_MAX_AGE_MS * FLIGHT_TICKS_PER_MS) {
		g_az_hb_diag.hb_valid = 0;
		g_az_hb_diag.hb_invalid++;
	}
#endif
	s_flight_baro_diag.current_tick = now;
	s_flight_baro_diag.max_control_gap_ms = s_fl.max_gap_ms;
	s_flight_baro_diag.missed_control_ticks = s_fl.missed_ticks;
}
#endif

// 编译期锁住指针接口的 4 字节地址；若以后增删成员导致偏移变化，构建直接失败。
#define FLIGHT_ALIGN4(expr) ((expr) & 3u)
typedef char flight_align_rc[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, rc)) ? -1 : 1];
typedef char flight_align_attc[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, attc)) ? -1 : 1];
typedef char flight_align_ratec[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, ratec)) ? -1 : 1];
typedef char flight_align_attitude[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, attitude)) ? -1 : 1];
typedef char flight_align_imu[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, imu)) ? -1 : 1];
typedef char flight_align_rate[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, rate)) ? -1 : 1];
typedef char flight_align_rc_cmd[FLIGHT_ALIGN4(__builtin_offsetof(RcInput, cmd)) ? -1 : 1];
typedef char flight_align_rc_pkt[FLIGHT_ALIGN4(__builtin_offsetof(RcInput, pkt_tick)) ? -1 : 1];
typedef char flight_align_event_cmd[FLIGHT_ALIGN4(__builtin_offsetof(RcInputEvent, cmd)) ? -1 : 1];
typedef char flight_align_euler_q[FLIGHT_ALIGN4(__builtin_offsetof(euler_q_t, q)) ? -1 : 1];
typedef char flight_align_euler_t[FLIGHT_ALIGN4(__builtin_offsetof(euler_q_t, t_ms)) ? -1 : 1];
typedef char flight_align_att_tgt[FLIGHT_ALIGN4(__builtin_offsetof(AttitudeControl, tgt_rate)) ? -1 : 1];
typedef char flight_align_rate_corr[FLIGHT_ALIGN4(__builtin_offsetof(RateControl, corr)) ? -1 : 1];
typedef char flight_align_mix_front[(__builtin_offsetof(MotorMixerOutput, front) & 1u) ? -1 : 1];



static void flight_state_reset(void)
{
	int i;

	RcInput_Init(&s_fl.rc);
	AttitudeControl_Init(&s_fl.attc);
	RateControl_Init(&s_fl.ratec);
	FlightSafety_Init(&s_fl.safety);

	AttitudeEstimate_Init(&s_fl.attitude);
	s_fl.stats_init = 0;
	s_fl.max_gap_ms = 0;
	s_fl.missed_ticks = 0;
	s_fl.last_actual = 0;
	ImuMeasure_Init(&s_fl.imu);
	for (i = 0; i < 3; i++) {
		s_fl.rate[i] = 0;
	}
}

// 传感器初始化成功后一次性建立模块状态；失败 1s 后重试。
void FlightLoop_Init(void)
{
	u32 now = clock_time();
	u8 rb = 0;
	u8 st;

#if C_FLIGHT_TIMING_DIAG
	FlightTiming_Init((FlightTiming *)&g_flight_timing);
#endif
#if defined(C_VERTICAL_FILTER_LINK_CHECK) && C_VERTICAL_FILTER_LINK_CHECK
	flight_vf_link_check();
#endif
#if C_AZ_SAMPLE_IMAGE
	AzSample_Init();
#endif
#if C_STATE_STATS
	StateStats_Init();
#endif
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
	flight_vf_diag_init();
#endif
#if C_AZ_HB_DIAG
	g_az_hb_diag.magic = 0x415A4842u; // "AZHB"
	g_az_hb_diag.az_updates = 0;
	g_az_hb_diag.az_valid = 0;
	g_az_hb_diag.az_invalid = 0;
	g_az_hb_diag.az_dropped = 0;
	g_az_hb_diag.az_tick = 0;
	g_az_hb_diag.az_mm_s2 = 0;
	g_az_hb_diag.hb_updates = 0;
	g_az_hb_diag.hb_valid = 0;
	g_az_hb_diag.hb_invalid = 0;
	g_az_hb_diag.hb_tick = 0;
	g_az_hb_diag.hb_mm = 0;
	g_az_hb_diag.hb_seq = 0;
	g_az_hb_diag.hb_seen_seq = 0;
	g_az_hb_diag.hb_dropped = 0;
	g_az_hb_diag.hb_zero_ready = 0;
	g_az_hb_diag.az_log_drop = 0;
	g_az_hb_diag.hb_log_drop = 0;
	g_az_hb_diag.st_log_drop = 0;
	g_az_hb_diag.pwm_max_ticks = 0;
	g_az_hb_diag.full_max_ticks = 0;
	g_az_hb_diag.remain_min_ticks = 0xFFFFFFFFu;
	g_az_hb_diag.missed_ticks = 0;
	g_az_hb_diag.missed_start = s_fl.missed_ticks;
	g_az_hb_diag.uart_drop = 0;
	s_ctrl_entry = 0;
	s_remain_min = 0xFFFFFFFFu;
	VerticalAccel_Init(&s_vaccel);
	BaroAltitude_Init(&s_baro_alt);
	AzHbLog_Init();
#endif
	if (s_fl.inited) {
		return;
	}
	if ((s32)(now - s_fl.retry_tick) < 0) {
		return;
	}
	s_fl.retry_tick = now + CLOCK_SYS_CLOCK_HZ;

	st = t3488_bench_init(C_GYRO_LPF_SEL, &rb);
	if (st) {
		(void)rb;
		return;
	}

	flight_state_reset();
	FlightSafety_InitPwm(&s_fl.safety);

#if C_FLIGHT_BARO_EN
	BaroMeasure_Init(clock_time());
#if C_BARO_RATE_DIAG
	// 气压采样率/时序诊断只旁听 BaroMeasure，不增加第二套采样。
	BaroRateDiag_Init(clock_time());
#endif
#if C_BARO64_EST_DIAG || C_BARO64_K3_ANY
	// 64 Hz B6/诊断估计只消费 BaroMeasure 的新序号。
	Baro64Est_Init(clock_time());
#endif
#if C_BARO64_K3_ANY
	// K3 200 Hz 估计链：64 Hz HB 入队，200 Hz 每拍更新。
	Baro200Est_Init();
#endif
#if C_BARO64_BHL_DIAG || C_BARO64_BHL200_DIAG
	// BHL 低通诊断与 B6 共用零点/HB，输出只走 UART。
	BaroBhlDiag_Init();
#endif
#if C_BARO64_MOTOR_DIAG
	BaroMotorDiag_Init();
#endif
#if C_BARO64_K3_ANY
	K3Hold_Init(&s_k3_hold);
	s_k3_key_press = 0;
#endif
	s_flight_baro_diag.magic = 0x31524142u;  // 小端字节为 BAR1。
#endif
	now = clock_time();
	s_fl.next_tick = now + FLIGHT_PERIOD_TICKS;
#if C_K3_DIAG
	K3Diag_Init();
#endif
#if C_K3_DIAG || C_TWO_STAGE_DIAG
	K3Baro_Init();
#endif
#if C_TWO_STAGE_DIAG
	TwoStage_Init();
#endif
#if C_AUTO_ALT
	AutoAlt_Init();
#endif
#if C_ALT_CURVE_UART
	AltCurve_Init();
#endif
#if C_HEIGHT_EST_MOTOR_DIAG
	// 电机振动诊断复用飞控采样链，不启动第二套 IMU/气压服务。
	MotorDiag_Init();
#endif
	s_fl.inited = 1;
}

// 收包路径：先消费 0001/0002，再更新同包目标；0001 在本包立即清四路。
void FlightLoop_OnRcPacket(unsigned short thr, unsigned short rot,
						   unsigned short fb, unsigned short lr,
						   unsigned short key)
{
	RcInputEvent ev;
	u32 now = clock_time();
	u8 thr_low, center, stop;

	if (!s_fl.inited) {
		return;
	}
	ev = RcInput_OnPacket(&s_fl.rc, thr, rot, fb, lr, key, now);

	thr_low = (ev.cmd[0] <= MOTOR_ARM_THR_MAX) ? 1 : 0;
	center = (ev.cmd[1] >= -MOTOR_ARM_STICK_MAX
			  && ev.cmd[1] <= MOTOR_ARM_STICK_MAX
			  && ev.cmd[2] >= -MOTOR_ARM_STICK_MAX
			  && ev.cmd[2] <= MOTOR_ARM_STICK_MAX
			  && ev.cmd[3] >= -MOTOR_ARM_STICK_MAX
			  && ev.cmd[3] <= MOTOR_ARM_STICK_MAX) ? 1 : 0;
	stop = FlightSafety_OnKey(&s_fl.safety, ev.key, ev.packet_valid,
							  thr_low, center, AttitudeEstimate_IsReady(&s_fl.attitude),
							  s_fl.rc.link);
	if (stop) {
		// 急停优先：先锁存并写四路 0 PWM，不再做同包目标换算。
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
		s_estop_pending = 1;
#endif
		FlightSafety_Lock(&s_fl.safety, stop);
		return;
	}
#if C_BARO64_K3_ANY
	if (FlightSafety_TakeDemoKey(&s_fl.safety)) {
		// 每个短按沿只置一次，长按或重复遥控包不会再次触发。
		s_k3_key_press = 1;
	}
#elif defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
	if (FlightSafety_TakeDemoKey(&s_fl.safety)) {
		// 每个短按沿只置一次，重复遥控包不会再次触发。
		s_alt_hold_key_press = 1;
	}
#elif C_BARO64_MOTOR_DIAG
	if (FlightSafety_TakeDemoKey(&s_fl.safety)) {
		// 电机诊断只把 K3 短按作为 UART 时间标记，不改变手动油门。
		BaroMotorDiag_OnKey(now);
	}
#endif
	if (ev.packet_valid) {
		AttitudeControl_OnStick(&s_fl.attc, ev.cmd);
	}
}

// 采样前安全门：失联/指令超时先把四路写 0，之后才允许读 IMU。
void FlightLoop_PreSampleSafety(void)
{
	if (!s_fl.rc.link) {
		AttitudeControl_Inhibit(&s_fl.attc);
		RateControl_ClearOutputs(&s_fl.ratec);
		FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_LINK);
	} else if (!s_fl.rc.cmd_ok) {
		AttitudeControl_Inhibit(&s_fl.attc);
		RateControl_ClearOutputs(&s_fl.ratec);
		FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_CMD);
	}
}

void FlightLoop_Process(void)
{
	short raw_a[3];
	u32 now, planned;
	u8 att_updated = 0;
#ifdef FLIGHT_STARTUP_TEST
	s_replay_att_updated = 0;
#endif
	u8 ctrl_ok = 0;
	u8 imu_ok = 1;
	u8 mixer_limited = 0;
	s32 thr_cmd;
	int i;

	if (!s_fl.inited) {
		FlightLoop_Init();
		return;
	}

	now = clock_time();
	if ((s32)(now - s_fl.next_tick) < 0) {
		return;
	}

	planned = s_fl.next_tick;
	s_fl.next_tick = planned + FLIGHT_PERIOD_TICKS;
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
	s_vf_entry_late = (u32)(now - planned);
	s_vf_tick_flags = 0;
	s_az_valid_tick = 0;
	s_vf_baro_ticks = 0;
	s_vf_filter_ticks = 0;
	s_vf_hb_ticks = 0;
	s_vf_log_ticks = 0;
	s_vf_pwm_end = 0;
#endif
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
	s_vf_ctrl_entry = now;
#endif
#if C_AZ_HB_DIAG
	s_ctrl_entry = now;
#endif
#if C_HEIGHT_EST_MOTOR_DIAG
	s_motor_entry = now;
#endif
#if C_BARO_RATE_DIAG
	BaroRateDiag_Begin(now, planned);
#endif
#if C_FLIGHT_TIMING_DIAG
	FlightTiming_CtrlBegin((FlightTiming *)&g_flight_timing, now);
#endif
	if (s_fl.stats_init) {
		u32 gap = now - s_fl.last_actual;
		u16 gap_ms = (u16)((gap + FLIGHT_TICKS_PER_MS / 2)
						   / FLIGHT_TICKS_PER_MS);

		if (gap_ms > s_fl.max_gap_ms) {
			s_fl.max_gap_ms = gap_ms;
		}
	}
	s_fl.last_actual = now;
	s_fl.stats_init = 1;
	if ((u32)(now - planned) >= FLIGHT_PERIOD_TICKS) {
		// 已错过至少一拍：从当前时刻重新排下一拍，不追发补拍。
		s_fl.missed_ticks += (u16)((now - planned) / FLIGHT_PERIOD_TICKS);
		s_fl.next_tick = now + FLIGHT_PERIOD_TICKS;
	}

	RcInput_UpdateTimeouts(&s_fl.rc, now);
	// 必须在下面的 t3488_read_6axis/Euler 之前完成四路清零。
	FlightLoop_PreSampleSafety();

		{
		ImuSample imu;
#if C_FLIGHT_TIMING_DIAG
		FlightTiming_ImuBegin((FlightTiming *)&g_flight_timing);
#endif
		u8 read_fail = ImuMeasure_Update(&s_fl.imu, &imu);

		for (i = 0; i < 3; i++) {
			raw_a[i] = imu.raw_acc[i];
		}
		if (read_fail) {
#if C_FLIGHT_TIMING_DIAG
			FlightTiming_ImuEnd((FlightTiming *)&g_flight_timing);
#endif
			imu_ok = 0;
#if C_AZ_HB_DIAG
			g_az_hb_diag.az_dropped++;
			g_az_hb_diag.az_valid = 0;
#endif
			AttitudeControl_ClearOutputs(&s_fl.attc);
			RateControl_ClearOutputs(&s_fl.ratec);
			FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_ATT);
		} else {
			for (i = 0; i < 3; i++) {
				s_fl.rate[i] = imu.gyro_q10[i];
			}
			att_updated = AttitudeEstimate_Update(&s_fl.attitude,
				imu.acc_mg, imu.gyro_q10, imu.tick, imu.dt_ticks);
#if C_HEIGHT_EST_MOTOR_DIAG
			// 复用本拍 IMU 和刚更新的姿态，AZ 只作为诊断预测输入。
			MotorDiag_OnImu(clock_time(), imu.tick, imu.dt_ticks,
							AttitudeEstimate_GetState(&s_fl.attitude),
							imu.acc_mg,
							imu.acc_pre_lpf_mg[2], imu.raw_acc[2],
							imu.gyro_q10, 1,
							AttitudeEstimate_IsReady(&s_fl.attitude),
							s_fl.safety.armed);
#endif
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
			// 诊断滤波使用本拍 VerticalAccel 的 FRD→NED + 重力补偿结果。
			if (att_updated
				&& imu.dt_ticks <= (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US
				&& AttitudeEstimate_IsReady(&s_fl.attitude)
				&& VerticalAccel_Update(&s_vf_vaccel,
					AttitudeEstimate_GetState(&s_fl.attitude),
					imu.acc_mg, imu.tick, imu.tick, 1, 1)) {
				s_az_valid_tick = 1;
				s_az_raw_z = imu.raw_acc[2];
				s_az_pre_z = imu.acc_pre_lpf_mg[2];
				s_az_post_z = imu.acc_mg[2];
				s_az_debias = s_vf_vaccel.az_mm_s2;
				if (s_vf_bias_ready)
					s_az_debias -= (s_vf_bias_q16 * 1000) / 65536;
				flight_vf_diag_az(flight_mm_to_q16(s_vf_vaccel.az_mm_s2),
								   imu.tick, imu.acc_mg, imu.gyro_q10,
								   imu.dt_ticks, s_fl.rc.cmd[0]);
			}
#endif
#if C_AZ_HB_DIAG
			g_az_hb_diag.az_updates++;
			if (att_updated
				&& imu.dt_ticks <= (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US
				&& AttitudeEstimate_IsReady(&s_fl.attitude)
				&& VerticalAccel_Update(&s_vaccel,
					AttitudeEstimate_GetState(&s_fl.attitude),
					imu.acc_mg, imu.tick, g_az_hb_diag.az_updates,
					1, 1)) {
				g_az_hb_diag.az_valid = 1;
				g_az_hb_diag.az_tick = imu.tick;
				g_az_hb_diag.az_mm_s2 = s_vaccel.az_mm_s2;
				AzHbLog_Az(imu.tick, g_az_hb_diag.az_updates,
						   s_vaccel.az_mm_s2, 1, 1, 1);
			} else {
				g_az_hb_diag.az_valid = 0;
				g_az_hb_diag.az_invalid++;
			}
#endif
#if C_FLIGHT_TIMING_DIAG
			FlightTiming_ImuEnd((FlightTiming *)&g_flight_timing);
#endif
			if (att_updated) {
				FlightSafety_NoteAttitude(&s_fl.safety);
#if C_AZ_SAMPLE_IMAGE
				{
					u8 still;
					s_azs_raw_z = imu.raw_acc[2];
					for (int ai = 0; ai < 3; ai++) {
						s_azs_pre[ai] = imu.acc_pre_lpf_mg[ai];
						s_azs_post[ai] = imu.acc_mg[ai];
					}
					for (int ai = 0; ai < 4; ai++)
						s_azs_q[ai] = AttitudeEstimate_GetState(&s_fl.attitude)->q[ai];
					still = Euler_IsStill(imu.acc_mg, imu.gyro_q10,
										  s_azs_prev, s_azs_prev_ok);
					s_azs_prev[0] = imu.acc_mg[0];
					s_azs_prev[1] = imu.acc_mg[1];
					s_azs_prev[2] = imu.acc_mg[2];
					s_azs_prev_ok = 1;
					s_azs_valid = still ? 2u : 1u;
				}
#endif
#ifdef FLIGHT_STARTUP_TEST
				s_replay_att_updated = 1;
#endif
			}
		}
	}
#ifdef FLIGHT_STARTUP_TEST
	s_replay_att_updated = att_updated;
#endif
	thr_cmd = s_fl.rc.cmd[0];
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
#if C_AUTO_ALT
	{
		s32 h_q16;
		s32 vz_q16;
		u8 alt_ok;
		TwoStage_Get(&h_q16, &vz_q16, &alt_ok);
		AutoAlt_Update(s_fl.safety.armed, alt_ok, h_q16, vz_q16,
					   s_fl.rc.cmd[0]);
		thr_cmd = g_auto_alt.out;
	}
#else
	{
		s32 h_q16;
		s32 vz_q16;
		u8 alt_ok;
#if C_TWO_STAGE_K3
		// 实飞候选：K3 使用两级互补输出。
		TwoStage_Get(&h_q16, &vz_q16, &alt_ok);
#elif C_K3_DIAG
		// 诊断版 K3 使用独立气压估计，不经过 AZ 融合。
		K3Baro_Get(now, &h_q16, &vz_q16, &alt_ok);
#else
		u32 hb_age = (u32)(now - s_vf_alt.sample_tick);
		h_q16 = s_vf_run.h_q16;
		vz_q16 = s_vf_run.vz_q16;
		// AZ 零偏、融合状态和最后一次有效 HB 都有效，且 HB 未超龄。
		alt_ok = (s_vf_bias_ready && s_vf_run.valid
			&& s_vf_hb_ready
			&& hb_age <= (u32)C_BARO_MAX_AGE_MS * FLIGHT_TICKS_PER_MS) ? 1u : 0u;
#endif
		AltHold_SetBasePwm(&s_alt_hold,
						   MotorMixer_Thrust(s_fl.rc.cmd[0]));
		s32 out = AltHold_Update(&s_alt_hold, s_alt_hold_key_press,
								 s_fl.safety.armed,
								 AttitudeEstimate_IsReady(&s_fl.attitude),
								 alt_ok, h_q16, vz_q16, s_fl.rc.cmd[0]);
		s_alt_hold_key_press = 0;
#if C_K3_DIAG
		K3Diag_Update(now, &s_alt_hold, s_alt_hold.trim,
					  s_alt_hold.base_throttle, out, s_fl.rc.cmd[0],
					  (u16)MotorMixer_Thrust(s_alt_hold.base_throttle),
					  (u16)MotorMixer_Thrust(out),
					  (s_alt_hold.last_h_q16 * 1000) / 65536,
					  (s_alt_hold.last_vz_q16 * 1000) / 65536,
					  alt_ok, s_fl.safety.armed);
#endif
#if C_TWO_STAGE_K3
		// 实飞候选：K3 输出真正进入混控。
		thr_cmd = out;
#elif C_K3_DIAG
		// 仅诊断：电机沿用当前手动油门。
		thr_cmd = s_fl.rc.cmd[0];
#else
		thr_cmd = out;
#endif
		g_alt_hold_diag.mode = s_alt_hold.mode;
		g_alt_hold_diag.exit_reason = s_alt_hold.exit_reason;
		g_alt_hold_diag.reject_reason = s_alt_hold.reject_reason;
		g_alt_hold_diag.target_h_q16 = s_alt_hold.target_h_q16;
		g_alt_hold_diag.trim = s_alt_hold.trim;
		g_alt_hold_diag.last_h_q16 = s_alt_hold.last_h_q16;
		g_alt_hold_diag.last_vz_q16 = s_alt_hold.last_vz_q16;
		g_alt_hold_diag.key_count = s_alt_hold.key_count;
		g_alt_hold_diag.enter_count = s_alt_hold.enter_count;
		g_alt_hold_diag.exit_count = s_alt_hold.exit_count;
		g_alt_hold_diag.reject_count = s_alt_hold.reject_count;
	}
#endif
#endif

#if C_BARO64_K3_ANY
	{
		s32 k3_h_q16;
		s32 k3_vz_q16;
		u32 k3_baro_tick;
		u8 k3_baro_ok;
		s32 k3_out;

		// 每拍先用最近 HB 推进 10 Hz 高度 + 3 Hz 垂速，再让 K3
		// 读取同拍结果；气压年龄仍按当前控制拍判断。
		Baro200Est_Step(now);
		k3_baro_ok = Baro200Est_GetControl(now, &k3_h_q16, &k3_vz_q16,
										   &k3_baro_tick);
		(void)k3_baro_tick;
		k3_out = K3Hold_Update(&s_k3_hold, s_k3_key_press,
							   s_fl.safety.armed,
							   (s_fl.rc.link && s_fl.rc.cmd_ok) ? 1u : 0u,
							   AttitudeEstimate_IsReady(&s_fl.attitude),
							   k3_baro_ok, k3_h_q16, k3_vz_q16,
							   s_fl.rc.cmd[0]);
		s_k3_key_press = 0;
		// 候选定高输出进入实际混控，之后仍由 FlightSafety 处理。
		thr_cmd = k3_out;
	}
#endif

	if (att_updated && s_fl.rc.link && s_fl.rc.cmd_ok) {
		AttitudeControl_Update(&s_fl.attc, AttitudeEstimate_GetState(&s_fl.attitude));
		RateControl_Update(&s_fl.ratec, s_fl.attc.tgt_rate, s_fl.rate);
		ctrl_ok = 1;
	} else {
		AttitudeControl_ClearOutputs(&s_fl.attc);
		RateControl_ClearOutputs(&s_fl.ratec);
	}

	FlightSafety_UpdateFaults(&s_fl.safety, s_fl.rc.link, s_fl.rc.cmd_ok,
							  att_updated, ctrl_ok);
	{
		MotorMixerOutput mix;

		{
			int base_pwm = MotorMixer_Thrust(thr_cmd);
			MotorMixer_Mix(base_pwm,
						   s_fl.ratec.corr[0], s_fl.ratec.corr[1],
						   s_fl.ratec.corr[2], &mix);
			mixer_limited = mix.limited;
			FlightSafety_Apply(&s_fl.safety, &mix);
#if C_K3_DIAG
			// 只有安全层写完后，四路实际 PWM 才是最终电机输出。
			K3Diag_Actual(LFmotDuty, LBmotDuty, RBmotDuty, RFmotDuty);
#endif
#if C_AUTO_ALT
			AutoAlt_Actual(LFmotDuty, LBmotDuty, RBmotDuty, RFmotDuty);
#endif
#if C_ALT_CURVE_UART
			{
				s32 c_h, c_vz;
				u8 c_ok;
				TwoStage_Get(&c_h, &c_vz, &c_ok);
				AltCurve_Update(now, c_h, s_vf_alt.hb_mm, c_vz,
								s_vf_alt.sample_sequence, c_ok,
								(u16)LFmotDuty);
			}
#endif
#if C_STATE_STATS
			StateStats_Update(now, s_fl.safety.armed, (u16)base_pwm,
							  LFmotDuty, LBmotDuty, RBmotDuty, RFmotDuty,
							  (g_vf_diag.live_h_q16 * 1000) / 65536,
							  (g_vf_diag.live_vz_q16 * 1000) / 65536,
							  s_vf_alt.sample_sequence,
							  s_vf_alt.hb_mm, g_vf_diag.az_used_q16,
							  g_vf_diag.full_max_ticks,
							  g_vf_diag.remain_min_ticks,
							  g_vf_diag.missed_ticks,
#if C_TWO_STAGE_DIAG
							  (s_vf_bias_ready && g_two_stage.valid) ? 1u : 0u);
#else
							  (s_vf_bias_ready && s_vf_run.valid
							   && s_vf_hb_ready
							   && (u32)(now - s_vf_alt.sample_tick)
								  <= (u32)C_BARO_MAX_AGE_MS * FLIGHT_TICKS_PER_MS) ? 1u : 0u);
#endif
#endif
#if C_AZ_SAMPLE_IMAGE
			if (s_azs_valid) {
				AzSample_Control(now, s_fl.safety.armed, thr_cmd, (u16)base_pwm,
								  LFmotDuty, LBmotDuty, RBmotDuty, RFmotDuty,
								  s_azs_pre, s_azs_post, s_azs_raw_z,
								  s_azs_q, 1, 1,
								  (s_azs_valid == 2u) ? 1u : 0u);
				s_azs_valid = 0;
			}
#endif
		}
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
		// 急停后确认四路 PWM 已清零，才允许第 2 段开始累计。
		if (s_estop_pending && !s_fl.safety.armed
			&& !(LFmotDuty | LBmotDuty | RBmotDuty | RFmotDuty)) {
			s_estop_seen = 1;
			s_estop_pending = 0;
		}
		{
			u16 pmin = LFmotDuty;
			u16 pmax = LFmotDuty;
			AzDiagSample ds;
			if (LBmotDuty < pmin) pmin = LBmotDuty;
			if (LBmotDuty > pmax) pmax = LBmotDuty;
			if (RBmotDuty < pmin) pmin = RBmotDuty;
			if (RBmotDuty > pmax) pmax = RBmotDuty;
			if (RFmotDuty < pmin) pmin = RFmotDuty;
			if (RFmotDuty > pmax) pmax = RFmotDuty;
			ds.now = now;
			ds.raw_z_lsb = s_az_raw_z;
			ds.pre_lpf_z_mg = s_az_pre_z;
			ds.post_lpf_z_mg = s_az_post_z;
			ds.az_mm_s2 = s_vf_vaccel.az_mm_s2;
			ds.az_debias_mm_s2 = s_az_debias;
			ds.pwm_min = pmin;
			ds.pwm_max = pmax;
			ds.armed = s_fl.safety.armed;
			ds.estop_seen = s_estop_seen;
			ds.bias_ready = s_vf_bias_ready;
			ds.valid = s_az_valid_tick;
#if !C_STATE_STATS && !C_K3_DIAG && !C_AUTO_ALT
			AzDiag_Sample(&ds);
#endif
		}
		// PWM 写完立即取时，后续用无符号差计算入口到 PWM 完成耗时。
		s_vf_pwm_end = clock_time();
#endif
	}
#if C_FLIGHT_TIMING_DIAG
	FlightTiming_CtrlEnd((FlightTiming *)&g_flight_timing, s_fl.next_tick);
	g_flight_timing.missed_ticks = s_fl.missed_ticks;
#endif

#if C_FLIGHT_BARO_EN
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
	{
		u32 bt0 = clock_time();
		u32 temp0 = BaroMeasure_GetTempUpdateCount();
		u32 retry0 = BaroMeasure_GetRetrySuccessCount()
			+ BaroMeasure_GetRetryExhaustedCount();
		flight_baro_step();
		s_vf_baro_ticks = clock_time() - bt0;
		s_vf_baro_step = BaroMeasure_GetLastStep();
		if (s_vf_baro_step >= 1u && s_vf_baro_step <= 5u)
			s_vf_tick_flags |= 8u; // 仅阶段 1–5 置 bit3
		if (BaroMeasure_GetTempUpdateCount() != temp0)
			s_vf_tick_flags |= 1u; // 温度更新
		if (s_vf_baro_step == 2u)
			s_vf_tick_flags |= 2u; // 仅阶段 2 置 bit1
	}
#else
	flight_baro_step();
#endif
#endif

#if C_AZ_HB_DIAG
	{
		u32 end;
		u32 total;
		u32 new_missed;
		s32 remain;

		g_az_hb_diag.pwm_max_ticks = g_flight_timing.ctrl_max_ticks;
		// 日志发送尝试在当前拍内完成，并计入整拍耗时。
		AzHbLog_Service();
		end = clock_time();
		total = end - s_ctrl_entry;
		remain = (s32)(s_fl.next_tick - end);
		new_missed = (u32)s_fl.missed_ticks
			- g_az_hb_diag.missed_start;
		if (remain < 0) remain = 0;
		if ((u32)remain < s_remain_min) s_remain_min = (u32)remain;
		if (total > g_az_hb_diag.full_max_ticks)
			g_az_hb_diag.full_max_ticks = total;
		g_az_hb_diag.remain_min_ticks = s_remain_min;
		g_az_hb_diag.missed_ticks = new_missed;
		g_az_hb_diag.uart_drop = AzHbLog_GetTxDrop();
		g_az_hb_diag.az_log_drop = AzHbLog_GetAzDrop();
		g_az_hb_diag.hb_log_drop = AzHbLog_GetHbDrop();
		g_az_hb_diag.st_log_drop = AzHbLog_GetStDrop();
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
		// 诊断只取整拍统计，不改变控制输出。
		g_vf_diag.full_max_ticks = g_az_hb_diag.full_max_ticks;
#endif
		// ST 记录截至上一拍；下一拍 Service 发送。
		AzHbLog_Stats(end, g_az_hb_diag.pwm_max_ticks,
					  g_az_hb_diag.full_max_ticks,
					  g_az_hb_diag.remain_min_ticks,
					  new_missed, g_az_hb_diag.az_dropped,
					  g_az_hb_diag.hb_dropped);
	}
#endif
#if C_GROUND_UART_DIAG
	{
		unsigned short dpwm[4];

		FlightSafety_GetPwm(&s_fl.safety, dpwm);
		GroundDiag_OnControl(thr_cmd, s_fl.rc.cmd[1],
							 s_fl.attc.tgt_rate,
							 s_fl.rate, s_fl.ratec.corr, dpwm,
							 raw_a, AttitudeEstimate_GetState(&s_fl.attitude)->q, imu_ok,
							 s_fl.safety.armed, mixer_limited);
	}
#endif
#if defined(C_VERTICAL_FILTER_DIAG) && C_VERTICAL_FILTER_DIAG
#if C_VF_SERIAL_LOG
	{
		u32 log0 = clock_time();
		vf_log_vf_10hz(clock_time());
		vf_log_service(clock_time(), s_fl.next_tick);
		s_vf_log_ticks = clock_time() - log0;
	}
#else
	s_vf_log_ticks = 0;
#endif
	{
		u32 end = clock_time();
		u32 dt = end - s_vf_ctrl_entry;
		// 直接用两个 u32 tick 相减，跨回绕不做大小比较。
		u32 pwm_ticks = FlightPwmTicks(s_vf_ctrl_entry, s_vf_pwm_end);
		s32 remain = (s32)(s_fl.next_tick - end);
		if (remain < 0) remain = 0;
		if ((u32)remain < g_vf_diag.remain_min_ticks)
			g_vf_diag.remain_min_ticks = (u32)remain;
		g_vf_diag.missed_ticks = s_fl.missed_ticks - s_vf_missed_start;
		if (dt > g_vf_diag.full_max_ticks)
			g_vf_diag.full_max_ticks = dt;
		if (dt >= (u32)(5u * 24000u)) {
			g_vf_diag.over5ms_count++;
			if (!g_vf_timeout.first_total) {
				g_vf_timeout.first_tick = s_vf_ctrl_entry;
				g_vf_timeout.first_total = dt;
				g_vf_timeout.first_late_us = (u16)(s_vf_entry_late / 24u);
				g_vf_timeout.first_pwm_us = (u16)(pwm_ticks / 24u);
				g_vf_timeout.first_baro_us = (u16)(s_vf_baro_ticks / 24u);
				g_vf_timeout.first_filter_us = (u16)(s_vf_filter_ticks / 24u);
				g_vf_timeout.first_log_us = (u16)(s_vf_log_ticks / 24u);
				g_vf_timeout.first_flags = (u16)(s_vf_tick_flags | 16u
					| ((u16)s_vf_baro_step << 8));
				g_vf_timeout.first_hb_us = (u16)(s_vf_hb_ticks / 24u);
			}
		}
		if (!g_vf_timeout.slow_total || dt > g_vf_timeout.slow_total) {
			g_vf_timeout.slow_tick = s_vf_ctrl_entry;
			g_vf_timeout.slow_total = dt;
			g_vf_timeout.slow_late_us = (u16)(s_vf_entry_late / 24u);
			g_vf_timeout.slow_pwm_us = (u16)(pwm_ticks / 24u);
			g_vf_timeout.slow_baro_us = (u16)(s_vf_baro_ticks / 24u);
			g_vf_timeout.slow_filter_us = (u16)(s_vf_filter_ticks / 24u);
			g_vf_timeout.slow_log_us = (u16)(s_vf_log_ticks / 24u);
			g_vf_timeout.slow_flags = (u16)(s_vf_tick_flags
				| ((u16)s_vf_baro_step << 8));
			g_vf_timeout.slow_hb_us = (u16)(s_vf_hb_ticks / 24u);
		}
		g_vf_diag.full_sum_ticks += dt;
		g_vf_diag.ctrl_count++;
	}
#endif
#if C_HEIGHT_EST_MOTOR_DIAG
	{
		u16 pwm[4];

		// 只旁听 FlightSafety 已写出的实际四路 PWM，不改变任何控制路径。
		FlightSafety_GetPwm(&s_fl.safety, pwm);
		MotorDiag_Service(clock_time(), s_motor_entry, s_fl.missed_ticks,
						  pwm, s_fl.safety.armed);
	}
#endif
#if C_BARO64_MOTOR_DIAG
	{
		u16 pwm[4];

		// PM 每样本一帧，优先于低频 B6；PWM 取安全层处理后的实际值。
		FlightSafety_GetPwm(&s_fl.safety, pwm);
		BaroMotorDiag_Service(clock_time(), pwm, s_fl.safety.armed);
	}
#endif
#if C_BARO64_EST_DIAG || C_BARO64_K3_ANY
	{
		u16 pwm[4];

		// 先发纯气压估计帧，确保其串口耗时计入后面的整拍余量统计。
		FlightSafety_GetPwm(&s_fl.safety, pwm);
		Baro64Est_Service(clock_time(), pwm);
#if C_BARO64_K3_ANY
		// K6 记录控制模式、锁存高度、修正量、请求油门和四路实际 PWM。
		K3Hold_Service(&s_k3_hold, clock_time(), pwm);
#endif
	}
#endif
#if C_BARO64_BHL200_DIAG
	// 200 Hz 版：每个控制拍用最近 HB 推进一步三路滤波；新样本在本拍
	// 首次参与后发送该样本的 BHL 帧。与 B6 共用非阻塞 UART。
	BaroBhlDiag_Step(clock_time());
#endif
#if C_BARO_RATE_DIAG
	// 本拍所有控制、气压和遥测结束后统计整拍余量；遥测发送时间也计入。
	BaroRateDiag_End(clock_time(), s_fl.next_tick, s_fl.missed_ticks);
#endif
}

// 供地面气压诊断读取当前安全状态和控制调度统计；不改变控制行为。
void FlightLoop_ResetDiagStats(void)
{
	s_fl.stats_init = 0;
	s_fl.max_gap_ms = 0;
	s_fl.missed_ticks = 0;
}

void FlightLoop_GetDiagStatus(u8 *armed, u16 pwm[4], u16 *max_gap_ms,
							  u16 *missed_ticks)
{
	if (armed) {
		*armed = s_fl.safety.armed;
	}
	if (pwm) {
		FlightSafety_GetPwm(&s_fl.safety, pwm);
	}
	if (max_gap_ms) {
		*max_gap_ms = s_fl.max_gap_ms;
	}
	if (missed_ticks) {
		*missed_ticks = s_fl.missed_ticks;
	}
}

#ifdef FLIGHT_STARTUP_TEST
// 仅主机启动路径回归：读取真实 FlightLoop 内部状态。
unsigned char FlightLoop_StartupTestReady(void)
{
	return AttitudeEstimate_IsReady(&s_fl.attitude);
}

unsigned char FlightLoop_StartupTestArmed(void)
{
	return s_fl.safety.armed;
}

unsigned int FlightLoop_StartupTestStillN(void) { return AttitudeEstimate_GetStillN(&s_fl.attitude); }
unsigned int FlightLoop_StartupTestStillTicks(void) { return AttitudeEstimate_GetStillTicks(&s_fl.attitude); }
int FlightLoop_StartupTestLpf(int i) { return s_fl.imu.lpf[i]; }
void FlightLoop_StartupTestPwm(unsigned short out[4])
{
	FlightSafety_GetPwm(&s_fl.safety, out);
}
#endif

#if defined(FLIGHT_K3_TEST) && C_BARO64_K3_ANY
// 仅主机 K3 候选回归使用：读取正常飞控入口内的定高控制状态。
const K3Hold *FlightLoop_K3TestState(void)
{
	return &s_k3_hold;
}
#endif

#ifdef FLIGHT_ORDER_TEST
// 仅主机顺序回归使用：建立最小可运行状态，不启动 IMU/PWM 采样。
void FlightLoop_OrderTestReset(void)
{
	RcInput_Init(&s_fl.rc);
	AttitudeControl_Init(&s_fl.attc);
	RateControl_Init(&s_fl.ratec);
	FlightSafety_Init(&s_fl.safety);
	FlightSafety_InitPwm(&s_fl.safety);
	s_fl.attitude.att.ready = 1;
	s_fl.rc.link = 1;
	s_fl.rc.cmd_ok = 1;
	s_fl.inited = 1;
}

void FlightLoop_OrderTestSetRc(unsigned char link, unsigned char cmd_ok)
{
	s_fl.rc.link = link;
	s_fl.rc.cmd_ok = cmd_ok;
}
#endif

#ifdef FLIGHT_STARTUP_TEST
unsigned char FlightLoop_StartupTestAttUpdated(void) { return s_replay_att_updated; }
unsigned char FlightLoop_StartupTestLockReason(void) { return s_fl.safety.reason; }
void FlightLoop_StartupTestGyro(int out[3])
{
	out[0] = s_fl.rate[0]; out[1] = s_fl.rate[1]; out[2] = s_fl.rate[2];
}
void FlightLoop_StartupTestQ(int out[4])
{
	const euler_q_t *q = AttitudeEstimate_GetState(&s_fl.attitude);
	out[0] = q->q[0]; out[1] = q->q[1];
	out[2] = q->q[2]; out[3] = q->q[3];
}
#endif
