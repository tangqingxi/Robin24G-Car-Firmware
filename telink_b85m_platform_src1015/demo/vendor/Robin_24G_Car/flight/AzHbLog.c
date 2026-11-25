#include "AzHbLog.h"
#include "FlightConfig.h"
#include "UserUart.h"

static char s_buf[UART_DATA_LEN];
static u32 s_last_stats_tick;
static u32 s_tx_drop;
static u8 s_header_sent;
static u8 s_stats_started;

static char *put_tag(char *p, const char *s)
{
	while (*s) *p++ = *s++;
	return p;
}

static char *put_u32(char *p, u32 v)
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

static char *put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return put_u32(p, (u32)v);
}

static u8 send_line(char *end)
{
	*end++ = '\n';
	*end = 0;
	if (!UartTrySend((unsigned char *)s_buf, (unsigned char)(end - s_buf))) {
		s_tx_drop++;
		return 0;
	}
	return 1;
}

static void send_header(void)
{
	char *p = s_buf;

	if (s_header_sent) return;
	p = put_tag(p, "kind,tick,seq,value,valid,att_ready,imu_valid,zero_ready,pwm_max,full_max,remain_min,missed,az_drop,hb_drop,tx_drop\n");
	if (UartTrySend((unsigned char *)s_buf, (unsigned char)(p - s_buf))) {
		s_header_sent = 1;
	} else {
		s_tx_drop++;
	}
}

void AzHbLog_Init(void)
{
	s_last_stats_tick = 0;
	s_tx_drop = 0;
	s_header_sent = 0;
	s_stats_started = 0;
}

void AzHbLog_Az(u32 tick, u32 seq, s32 az_mm_s2, u8 valid,
				u8 att_ready, u8 imu_valid)
{
	char *p = s_buf;

	if (!s_header_sent) {
		send_header();
	}
	p = put_tag(p, "AZ,");
	p = put_u32(p, tick); *p++ = ',';
	p = put_u32(p, seq); *p++ = ',';
	p = put_s32(p, az_mm_s2); *p++ = ',';
	p = put_u32(p, valid); *p++ = ',';
	p = put_u32(p, att_ready); *p++ = ',';
	p = put_u32(p, imu_valid);
	p = put_tag(p, ",0,0,0,0,0,0,0");
	(void)send_line(p);
}

void AzHbLog_Hb(u32 tick, u32 seq, s32 hb_mm, u8 valid, u8 zero_ready)
{
	char *p = s_buf;

	if (!s_header_sent) {
		send_header();
	}
	p = put_tag(p, "HB,");
	p = put_u32(p, tick); *p++ = ',';
	p = put_u32(p, seq); *p++ = ',';
	p = put_s32(p, hb_mm); *p++ = ',';
	p = put_u32(p, valid); *p++ = ',';
	p = put_tag(p, "0,0,");
	p = put_u32(p, zero_ready);
	p = put_tag(p, ",0,0,0,0,0,0,0");
	(void)send_line(p);
}

u32 AzHbLog_GetTxDrop(void) { return s_tx_drop; }

void AzHbLog_Stats(u32 now_tick, u32 pwm_max_ticks, u32 full_max_ticks,
				   u32 remain_min_ticks, u32 missed_ticks,
				   u32 az_dropped, u32 hb_dropped)
{
	char *p = s_buf;
	u32 now_ms = now_tick / FLIGHT_TICKS_PER_MS;

	if (!s_header_sent) {
		send_header();
		return;
	}
	if (!s_stats_started) {
		s_stats_started = 1;
		s_last_stats_tick = now_tick;
		return;
	}
	if ((u32)(now_tick - s_last_stats_tick) < 1000u * FLIGHT_TICKS_PER_MS) {
		return;
	}
	s_last_stats_tick = now_tick;
	p = put_tag(p, "ST,");
	p = put_u32(p, now_ms);
	p = put_tag(p, ",0,0,0,0,0,0,");
	p = put_u32(p, pwm_max_ticks); *p++ = ',';
	p = put_u32(p, full_max_ticks); *p++ = ',';
	p = put_u32(p, remain_min_ticks); *p++ = ',';
	p = put_u32(p, missed_ticks); *p++ = ',';
	p = put_u32(p, az_dropped); *p++ = ',';
	p = put_u32(p, hb_dropped); *p++ = ',';
	p = put_u32(p, s_tx_drop);
	(void)send_line(p);
}
