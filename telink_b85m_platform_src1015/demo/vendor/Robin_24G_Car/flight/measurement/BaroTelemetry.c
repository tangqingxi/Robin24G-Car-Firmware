#include "FlightConfig.h"
#include "BaroTelemetry.h"
#include "BaroHb.h"

extern volatile unsigned char uart_send_end;
u8 UartTrySend(unsigned char *dat, unsigned char len);
#ifdef FLIGHT_HOST_TEST
extern unsigned int clock_time(void);
#else
#include "driver.h"
unsigned char *UartIdleTxBuffer(void);
#endif

#define BARO_TELEM_TICKS \
	((u32)C_BARO_TELEM_MS * FLIGHT_TICKS_PER_MS)

static u32 s_emit_tick;
static u32 s_emit_seq;
static u8 s_pending;
#ifdef FLIGHT_HOST_TEST
static char s_frame[96];
#endif

static char *bt_put_str(char *p, const char *s)
{
	while (*s) *p++ = *s++;
	return p;
}

static char *bt_put_u32(char *p, u32 v)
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

static char *bt_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return bt_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return bt_put_u32(p, (u32)v);
}

static char *bt_put_hex32(char *p, u32 v)
{
	static const char hex[] = "0123456789ABCDEF";
	s8 i;

	for (i = 7; i >= 0; i--) *p++ = hex[(v >> (i * 4)) & 0x0Fu];
	return p;
}

/* B6 帧保留原字段顺序：
 * B6,tick,seq,pwm0..3,hb_mm,h_mm,vz_mm_s,p_01pa,pressure_tick,dt_ms,flags
 * h_mm/vz_mm_s 为兼容占位，闭环高度/垂速由 K6 回传。 */
static u8 bt_send(const u16 pwm[4])
{
#ifdef FLIGHT_HOST_TEST
	char *frame = s_frame;
#else
	char *frame = (char *)UartIdleTxBuffer();
	if (!frame) return 0;
#endif
	s32 hb_q16;
	char *p = bt_put_str(frame, "B6,");

	BaroHb_GetQ16(&hb_q16);
	p = bt_put_hex32(p, (u32)clock_time());
	*p++ = ',';
	p = bt_put_u32(p, s_emit_seq);
	for (u8 i = 0; i < 4; i++) {
		*p++ = ',';
		p = bt_put_u32(p, pwm[i]);
	}
	*p++ = ',';
	p = bt_put_s32(p, BaroHb_Q16ToMM(hb_q16));
	*p++ = ',';
	p = bt_put_s32(p, 0);
	*p++ = ',';
	p = bt_put_s32(p, 0);
	*p++ = ',';
	p = bt_put_s32(p, BaroHb_GetPressure01Pa());
	*p++ = ',';
	p = bt_put_hex32(p, BaroHb_GetSampleTick());
	*p++ = ',';
	p = bt_put_u32(p, BaroHb_GetDtMs());
	*p++ = ',';
	p = bt_put_u32(p, BaroHb_GetFlags());
	*p++ = '\n';
	return UartTrySend((unsigned char *)frame, (unsigned char)(p - frame));
}

void BaroTelemetry_Init(u32 now)
{
	s_emit_tick = now;
	s_emit_seq = 0;
	s_pending = 0;
}

void BaroTelemetry_Service(u32 now, const u16 pwm[4])
{
	if (!BaroHb_HasSample()) return;

	if ((u32)(now - s_emit_tick) >= BARO_TELEM_TICKS) {
		s_emit_tick = now;
		s_emit_seq++;
		s_pending = 1;
	}
	if (s_pending && uart_send_end) {
		if (bt_send(pwm)) s_pending = 0;
	}
}
