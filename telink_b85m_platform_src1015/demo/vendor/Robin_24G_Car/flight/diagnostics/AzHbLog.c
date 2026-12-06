#include "AzHbLog.h"
#include "FlightConfig.h"
#include "UserUart.h"

// 统一的非阻塞发送入口：HB/ST 优先，AZ 使用剩余机会。
static char s_buf[UART_DATA_LEN];
static char s_az[64];
static char s_hb[64];
static char s_st[96];
static u32 s_az_tick, s_az_seq, s_hb_tick, s_hb_seq, s_st_tick;
static u32 s_az_value, s_hb_value;
static u32 s_pwm, s_full, s_remain, s_missed;
static u32 s_az_drop, s_hb_drop, s_st_drop, s_tx_drop;
static u32 s_sensor_az_drop, s_sensor_hb_drop;
static u8 s_az_valid, s_az_att, s_az_imu;
static u8 s_hb_valid, s_hb_zero;
static u8 s_az_pending, s_hb_pending, s_st_pending, s_header_sent;
static u8 s_stats_started;
static u32 s_last_stats_tick;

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

static u8 send_buf(const char *buf)
{
	unsigned int len = 0;

	while (buf[len]) len++;
	if (!UartTrySend((unsigned char *)buf, (unsigned char)len)) {
		s_tx_drop++;
		return 0;
	}
	return 1;
}

static void build_header(void)
{
	char *p = s_buf;

	p = put_tag(p, "kind,tick,seq,value,valid,att_ready,imu_valid,zero_ready,pwm_max,full_max,remain_min,missed,az_drop,hb_drop,tx_drop\n");
	*p = 0;
	if (send_buf(s_buf)) s_header_sent = 1;
}

static void build_az(void)
{
	char *p = s_az;

	p = put_tag(p, "AZ,");
	p = put_u32(p, s_az_tick); *p++ = ',';
	p = put_u32(p, s_az_seq); *p++ = ',';
	p = put_s32(p, (s32)s_az_value); *p++ = ',';
	p = put_u32(p, s_az_valid); *p++ = ',';
	p = put_u32(p, s_az_att); *p++ = ',';
	p = put_u32(p, s_az_imu);
	p = put_tag(p, ",0,0,0,0,0,0,0,0");
	*p++ = '\n'; *p = 0;
}

static void build_hb(void)
{
	char *p = s_hb;

	p = put_tag(p, "HB,");
	p = put_u32(p, s_hb_tick); *p++ = ',';
	p = put_u32(p, s_hb_seq); *p++ = ',';
	p = put_s32(p, (s32)s_hb_value); *p++ = ',';
	p = put_u32(p, s_hb_valid); *p++ = ',';
	p = put_tag(p, "0,0,");
	p = put_u32(p, s_hb_zero);
	p = put_tag(p, ",0,0,0,0,0,0,0");
	*p++ = '\n'; *p = 0;
}

static void build_st(void)
{
	char *p = s_st;

	p = put_tag(p, "ST,");
	p = put_u32(p, s_st_tick);
	p = put_tag(p, ",0,0,0,0,0,0,");
	p = put_u32(p, s_pwm); *p++ = ',';
	p = put_u32(p, s_full); *p++ = ',';
	p = put_u32(p, s_remain); *p++ = ',';
	p = put_u32(p, s_missed); *p++ = ',';
	p = put_u32(p, s_az_drop + s_sensor_az_drop); *p++ = ',';
	p = put_u32(p, s_hb_drop + s_sensor_hb_drop); *p++ = ',';
	p = put_u32(p, s_tx_drop);
	*p++ = '\n'; *p = 0;
}

void AzHbLog_Init(void)
{
	s_az_pending = s_hb_pending = s_st_pending = 0;
	s_header_sent = 0;
	s_stats_started = 0;
	s_last_stats_tick = 0;
	s_az_drop = s_hb_drop = s_st_drop = s_tx_drop = 0;
	s_sensor_az_drop = s_sensor_hb_drop = 0;
}

void AzHbLog_Az(u32 tick, u32 seq, s32 az_mm_s2, u8 valid,
				u8 att_ready, u8 imu_valid)
{
	if (s_az_pending) s_az_drop++;
	s_az_tick = tick;
	s_az_seq = seq;
	s_az_value = (u32)az_mm_s2;
	s_az_valid = valid;
	s_az_att = att_ready;
	s_az_imu = imu_valid;
	build_az();
	s_az_pending = 1;
}

void AzHbLog_Hb(u32 tick, u32 seq, s32 hb_mm, u8 valid, u8 zero_ready)
{
	if (s_hb_pending) s_hb_drop++;
	s_hb_tick = tick;
	s_hb_seq = seq;
	s_hb_value = (u32)hb_mm;
	s_hb_valid = valid;
	s_hb_zero = zero_ready;
	build_hb();
	s_hb_pending = 1;
}

void AzHbLog_Stats(u32 now_tick, u32 pwm_max_ticks, u32 full_max_ticks,
				   u32 remain_min_ticks, u32 missed_ticks,
				   u32 az_dropped, u32 hb_dropped)
{
	if (!s_stats_started) {
		s_stats_started = 1;
		s_last_stats_tick = now_tick;
		return;
	}
	if ((u32)(now_tick - s_last_stats_tick) < 1000u * FLIGHT_TICKS_PER_MS) {
		return;
	}
	s_last_stats_tick = now_tick;
	if (s_st_pending) s_st_drop++;
	s_st_tick = now_tick;
	s_pwm = pwm_max_ticks;
	s_full = full_max_ticks;
	s_remain = remain_min_ticks;
	s_missed = missed_ticks;
	s_sensor_az_drop = az_dropped;
	s_sensor_hb_drop = hb_dropped;
	build_st();
	s_st_pending = 1;
}

u8 AzHbLog_Service(void)
{
	if (!s_header_sent) {
		build_header();
		return 0;
	}
	// HB/ST 各自保留优先机会；都为空时才发送可覆盖的 AZ 快照。
	if (s_hb_pending) {
		if (send_buf(s_hb)) s_hb_pending = 0;
		return 1;
	}
	if (s_st_pending) {
		if (send_buf(s_st)) s_st_pending = 0;
		return 1;
	}
	if (s_az_pending) {
		if (send_buf(s_az)) s_az_pending = 0;
		return 1;
	}
	return 1;
}

u32 AzHbLog_GetTxDrop(void) { return s_tx_drop; }
u32 AzHbLog_GetAzDrop(void) { return s_az_drop; }
u32 AzHbLog_GetHbDrop(void) { return s_hb_drop; }
u32 AzHbLog_GetStDrop(void) { return s_st_drop; }
