/*
 * ThrustTelemetry.c
 *
 * 拆桨台架 FTB + FTA 文本帧，100 ms 周期非阻塞；不改变控制行为。
 * 已分配推力 e0..e3 和 FTA 的 T/τ 都是按 K_F×PWM² 反算的估算值，
 * 不是实测推力。
 */
#include "FlightConfig.h"

#if C_FLIGHT_THRUST_TELEM

#include "ThrustTelemetry.h"
#include "MotorMixer.h"
#include "UserUart.h"

extern volatile unsigned char uart_send_end;
u8 UartTrySend(unsigned char *dat, unsigned char len);
#ifndef FLIGHT_HOST_TEST
unsigned char *UartIdleTxBuffer(void);
#else
static char s_frame[400];
static char s_ta_frame[256];
#endif

#define TT_PERIOD_TICKS ((u32)C_THRUST_TELEM_MS * FLIGHT_TICKS_PER_MS)

static u32 s_emit_tick;
static u32 s_tick_start;
static u16 s_seq;
static u16 s_udrop;
static u16 s_tick_max_us;
/* FTB 发出时同一控制拍的 FTA 快照；UART 忙时下一拍继续发送。
 * 力矩按 16 个 Q20 LSB 量化成 s16，节省静态 RAM；位定义见下。 */
#define TA_FLAG_LIMITED  0x01u
#define TA_FLAG_ARMED    0x40u
#define TA_FLAG_PENDING  0x80u

static struct {
	s32 total_q16;
	s16 tau[3];
	u16 pwm[4];
	u8 flags;
} s_ta;
/* K3 最近一次模式事件：事件码、前一拍/首拍请求总推力（0.01 N）
 * 和事件发生的毫秒时间戳（u16 回绕）。 */
static u8 s_k3_event;
static u16 s_k3_prev_cn;
static u16 s_k3_first_cn;
static u16 s_k3_ms;

static char *tt_str(char *p, const char *s)
{
	while (*s) *p++ = *s++;
	return p;
}

static char *tt_u32(char *p, u32 v)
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

static char *tt_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return tt_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return tt_u32(p, (u32)v);
}

static char *tt_hex32(char *p, u32 v)
{
	static const char hex[] = "0123456789ABCDEF";
	s8 i;

	for (i = 7; i >= 0; i--) *p++ = hex[(v >> (i * 4)) & 0x0Fu];
	return p;
}

/* 总推力 Q16 N → 0.01 N，四舍五入；事件记录用，避免额外 32 位字段。 */
static u16 tt_total_to_cn(s32 total_q16)
{
	s32 v;

	if (total_q16 <= 0) return 0;
	v = (total_q16 * 100 + 32768) >> 16;
	if (v > 0xFFFF) v = 0xFFFF;
	return (u16)v;
}

static u8 tt_send(u32 now, u8 mode, u8 armed, const int cmd[4],
				  s32 total_q16, const AttitudeControl *ac,
				  const s32 tau[3], const s32 rate[3],
				  const u16 pwm[4], u8 limited, u16 missed)
{
#ifdef FLIGHT_HOST_TEST
	char *frame = s_frame;
#else
	char *frame = (char *)UartIdleTxBuffer();
	if (!frame) return 0;
#endif
	char *p = tt_str(frame, "FTB,");
	u8 i;

	p = tt_hex32(p, now);
	*p++ = ',';
	p = tt_u32(p, s_seq);
	*p++ = ',';
	p = tt_u32(p, mode);
	*p++ = ',';
	p = tt_u32(p, armed);
	*p++ = ',';
	for (i = 0; i < 4; i++) {
		p = tt_s32(p, cmd[i]);
		*p++ = ',';
	}
	p = tt_s32(p, total_q16);
	*p++ = ',';
	p = tt_s32(p, ac->tgt_att[0]);
	*p++ = ',';
	p = tt_s32(p, ac->tgt_att[1]);
	*p++ = ',';
	p = tt_s32(p, ac->yaw_deg100);
	*p++ = ',';
	p = tt_s32(p, ac->tgt_yaw_rate);
	*p++ = ',';
	for (i = 0; i < 3; i++) {
		p = tt_s32(p, ac->tgt_rate[i]);
		*p++ = ',';
	}
	for (i = 0; i < 3; i++) {
		p = tt_s32(p, rate[i]);
		*p++ = ',';
	}
	for (i = 0; i < 3; i++) {
		p = tt_s32(p, tau[i]);
		*p++ = ',';
	}
	p = tt_u32(p, limited);
	*p++ = ',';
	for (i = 0; i < 4; i++) {
		p = tt_u32(p, pwm[i]);
		*p++ = ',';
	}
	p = tt_u32(p, s_tick_max_us);
	*p++ = ',';
	p = tt_u32(p, missed);
	*p++ = ',';
	p = tt_u32(p, s_udrop);
	*p++ = ',';
	// K3 最近事件及其前一拍/首拍请求总推力；age 为距事件发生的毫秒数。
	p = tt_u32(p, s_k3_event);
	*p++ = ',';
	p = tt_u32(p, s_k3_prev_cn);
	*p++ = ',';
	p = tt_u32(p, s_k3_first_cn);
	*p++ = ',';
	p = tt_u32(p, (u16)((u16)(now / FLIGHT_TICKS_PER_MS) - s_k3_ms));
	*p++ = '\n';
	return UartTrySend((unsigned char *)frame, (unsigned char)(p - frame));
}

/* 分配诊断帧：按四路实际 PWM 反算总推力和三轴力矩，记录与请求值的
 * 差额、碰限电机位图。所有量都是模型估算值。 */
static u8 ta_send(u32 now)
{
#ifdef FLIGHT_HOST_TEST
	char *frame = s_ta_frame;
#else
	char *frame = (char *)UartIdleTxBuffer();
	if (!frame) return 0;
#endif
	char *p = tt_str(frame, "FTA,");
	const u16 *pwm = s_ta.pwm;
	s32 total_req_q16 = s_ta.total_q16;
	s32 tau_req[3];
	s32 f[4];
	s32 t_act;
	s32 tau_act[3];
	s32 dtau[3];
	u8 armed = (s_ta.flags & TA_FLAG_ARMED) ? 1u : 0u;
	u8 limited = (s_ta.flags & TA_FLAG_LIMITED) ? 1u : 0u;
	u8 sat_hi = 0;
	u8 sat_lo = 0;
	u8 i;

	for (i = 0; i < 3; i++) tau_req[i] = (s32)s_ta.tau[i] * 16;
	p = tt_hex32(p, now);
	*p++ = ',';
	p = tt_u32(p, s_seq);
	*p++ = ',';
	p = tt_u32(p, armed);
	*p++ = ',';
	for (i = 0; i < 4; i++) {
		f[i] = MotorMixer_ThrustFromPwmQ16(pwm[i]);
	}
	t_act = f[0] + f[1] + f[2] + f[3];
	// 与实际混控相同的通道符号：front/rear/left/right。
	tau_act[0] = ((f[2] - f[3]) * MODEL_ARM_ROLL_Q16) >> 12;
	tau_act[1] = ((f[0] - f[1]) * MODEL_ARM_PITCH_Q16) >> 12;
	tau_act[2] = ((f[2] + f[3] - f[0] - f[1]) * MODEL_KAPPA_Q16) >> 12;
	for (i = 0; i < 3; i++) {
		dtau[i] = tau_act[i] - tau_req[i];
	}
	// 上锁停机或 T≤0 时四路本来就应该为 0，不记为碰限。
	if (armed && total_req_q16 > 0) {
		for (i = 0; i < 4; i++) {
			if (pwm[i] >= MOTOR_PWM_MAX) sat_hi |= (u8)(1u << i);
			if (pwm[i] <= MOTOR_PWM_MIN_RUN) sat_lo |= (u8)(1u << i);
		}
	}
	p = tt_s32(p, total_req_q16);
	*p++ = ',';
	p = tt_s32(p, t_act);
	*p++ = ',';
	p = tt_s32(p, t_act - total_req_q16);
	*p++ = ',';
	for (i = 0; i < 3; i++) {
		p = tt_s32(p, tau_req[i]);
		*p++ = ',';
	}
	for (i = 0; i < 3; i++) {
		p = tt_s32(p, tau_act[i]);
		*p++ = ',';
	}
	for (i = 0; i < 3; i++) {
		p = tt_s32(p, dtau[i]);
		*p++ = ',';
	}
	p = tt_u32(p, sat_hi);
	*p++ = ',';
	p = tt_u32(p, sat_lo);
	*p++ = ',';
	p = tt_u32(p, limited);
	*p++ = ',';
	// 每路实际 PWM 反算的已分配推力估算，Q16 N。
	for (i = 0; i < 4; i++) {
		p = tt_s32(p, f[i]);
		if (i < 3) *p++ = ',';
	}
	*p++ = '\n';
	return UartTrySend((unsigned char *)frame, (unsigned char)(p - frame));
}

void ThrustTelemetry_Init(u32 now)
{
	s_emit_tick = now;
	s_tick_start = now;
	s_seq = 0;
	s_udrop = 0;
	s_tick_max_us = 0;
	s_ta.total_q16 = 0;
	s_ta.tau[0] = s_ta.tau[1] = s_ta.tau[2] = 0;
	for (u8 i = 0; i < 4; i++) s_ta.pwm[i] = 0;
	s_ta.flags = 0;
	s_k3_event = 0;
	s_k3_prev_cn = 0;
	s_k3_first_cn = 0;
	s_k3_ms = 0;
}

void ThrustTelemetry_TickStart(u32 now)
{
	s_tick_start = now;
}

void ThrustTelemetry_TickEnd(u32 now)
{
	u32 us = (now - s_tick_start) / FLIGHT_TICKS_PER_US;

	if (us > 0xFFFFu) us = 0xFFFFu;
	if ((u16)us > s_tick_max_us) s_tick_max_us = (u16)us;
}

void ThrustTelemetry_Service(u32 now, u8 mode, u8 armed,
							 const int cmd[4], s32 total_thrust_q16,
							 const AttitudeControl *ac,
							 const s32 tau[3], const s32 rate[3],
							 const u16 pwm[4], u8 limited, u16 missed,
							 u8 k3_event, s32 k3_prev_total_q16,
							 s32 k3_first_total_q16)
{
	u8 ftb_sent = 0;

	// 锁存最近一次 K3 模式事件；事件之间未到发送周期也不丢记录。
	if (k3_event) {
		s_k3_event = k3_event;
		s_k3_prev_cn = tt_total_to_cn(k3_prev_total_q16);
		s_k3_first_cn = tt_total_to_cn(k3_first_total_q16);
		s_k3_ms = (u16)(now / FLIGHT_TICKS_PER_MS);
	}
	// 只在 UART 空闲且上一对帧已发完时锁存新的一拍；FTB 与 FTA
	// 共用 s_emit_tick 和 s_seq，保证两帧来自同一控制拍。
	if (!(s_ta.flags & TA_FLAG_PENDING) && uart_send_end
		&& (u32)(now - s_emit_tick) >= TT_PERIOD_TICKS) {
		s_emit_tick = now;
		s_seq++;
		if (tt_send(now, mode, armed, cmd, total_thrust_q16, ac,
					tau, rate, pwm, limited, missed)) {
			// FTB 已从本拍数据发出，立即锁存同一拍的 FTA 字段。
			s_ta.total_q16 = total_thrust_q16;
			for (int i = 0; i < 3; i++) {
				s32 v = tau[i];
				s_ta.tau[i] = (s16)((v >= 0)
					? ((v + 8) / 16)
					: -(((-v) + 8) / 16));
			}
			for (int i = 0; i < 4; i++) s_ta.pwm[i] = pwm[i];
			s_ta.flags = (u8)(TA_FLAG_PENDING
							  | (armed ? TA_FLAG_ARMED : 0u)
							  | (limited ? TA_FLAG_LIMITED : 0u));
			ftb_sent = 1;
		} else if (s_udrop < 0xFFFFu) {
			s_udrop++;
		}
	}
	// FTA 至少下一拍发送；UART 忙时继续重试，但始终使用锁存拍的数据。
	if (!ftb_sent && (s_ta.flags & TA_FLAG_PENDING) && uart_send_end) {
		if (ta_send(s_emit_tick)) {
			s_ta.flags &= (u8)~TA_FLAG_PENDING;
		}
	}
}

#endif /* C_FLIGHT_THRUST_TELEM */
