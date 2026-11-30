#include "FlightConfig.h"
#if C_ALT_CURVE_UART
#include "AltCurveLog.h"
#include "UserUart.h"

AltCurveDiag g_alt_curve;
static u32 s_div;
static u32 s_last_seq;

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

void AltCurve_Init(void)
{
	g_alt_curve.magic = 0x414C4331u; // "ALC1"
	g_alt_curve.attempts = 0;
	g_alt_curve.sent = 0;
	g_alt_curve.dropped = 0;
	s_last_seq = 0;
	s_div = 0;
}

void AltCurve_Update(u32 tick, s32 h_q16, s32 hb_mm, s32 vz_q16,
					 u32 hb_seq, u8 valid, u16 actual_pwm)
{
	char buf[80];
	char *p = buf;
	u8 new_hb;
	s32 h_mm = (h_q16 * 1000) / 65536;
	s32 vz_mm_s = (vz_q16 * 1000) / 65536;

	if (++s_div < 8u) return; // 200 Hz / 8 = 25 Hz
	s_div = 0;
	g_alt_curve.attempts++;
	new_hb = (hb_seq != 0 && hb_seq != s_last_seq) ? 1u : 0u;
	*p++ = 'A'; *p++ = 'T'; *p++ = ',';
	p = put_u32(p, tick); *p++ = ',';
	p = put_s32(p, h_mm); *p++ = ',';
	p = put_s32(p, hb_mm); *p++ = ',';
	p = put_s32(p, vz_mm_s); *p++ = ',';
	p = put_u32(p, valid ? 1u : 0u); *p++ = ',';
	p = put_u32(p, new_hb); *p++ = ',';
	p = put_u32(p, actual_pwm); *p++ = '\n';
	*p = 0;
	if (UartTrySend((unsigned char *)buf,
					(unsigned char)(p - buf))) {
		g_alt_curve.sent++;
		s_last_seq = hb_seq;
	} else {
		g_alt_curve.dropped++;
	}
}
#endif
