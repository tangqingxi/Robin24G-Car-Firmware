/*
 * ThrustTelemetry.c
 *
 * 拆桨台架 FTB 文本帧，10 Hz 非阻塞；不改变控制行为。
 * 已分配推力 e0..e3 是按 K_F×PWM² 反算的估算值，不是实测推力。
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
static char s_frame[320];
#endif

#define TT_PERIOD_TICKS ((u32)(FLIGHT_LOOP_HZ / 10u))

static u32 s_emit_tick;
static u32 s_tick_start;
static u16 s_seq;
static u16 s_udrop;
static u16 s_tick_max_us;
static u8 s_pending;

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
	for (i = 0; i < 4; i++) {
		p = tt_s32(p, MotorMixer_ThrustFromPwmQ16(pwm[i]));
		*p++ = ',';
	}
	p = tt_u32(p, s_tick_max_us);
	*p++ = ',';
	p = tt_u32(p, missed);
	*p++ = ',';
	p = tt_u32(p, s_udrop);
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
	s_pending = 0;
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
							 const u16 pwm[4], u8 limited, u16 missed)
{
	if (!s_pending && (u32)(now - s_emit_tick) >= TT_PERIOD_TICKS) {
		s_emit_tick = now;
		s_seq++;
		s_pending = 1;
	}
	if (s_pending && uart_send_end) {
		if (tt_send(now, mode, armed, cmd, total_thrust_q16, ac,
					tau, rate, pwm, limited, missed)) {
			s_pending = 0;
		} else if (s_udrop < 0xFFFFu) {
			s_udrop++;
		}
	}
}

#endif /* C_FLIGHT_THRUST_TELEM */
