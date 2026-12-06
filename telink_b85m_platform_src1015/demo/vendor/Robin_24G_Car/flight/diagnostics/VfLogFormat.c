#include "VfLogFormat.h"

static u8 put_ch(char *buf, u8 cap, u8 *n, char c)
{
	if (*n >= cap) return 0;
	buf[(*n)++] = c;
	return 1;
}

static u8 put_u32(char *buf, u8 cap, u8 *n, u32 v)
{
	char tmp[10];
	int i = 0;

	do {
		tmp[i++] = (char)('0' + v % 10u);
		v /= 10u;
	} while (v && i < 10);
	while (i) {
		if (!put_ch(buf, cap, n, tmp[--i])) return 0;
	}
	return 1;
}

static u8 put_s32(char *buf, u8 cap, u8 *n, s32 v)
{
	if (v < 0) {
		if (!put_ch(buf, cap, n, '-')) return 0;
		return put_u32(buf, cap, n, (u32)(-(v + 1)) + 1u);
	}
	return put_u32(buf, cap, n, (u32)v);
}

static u8 put_tag(char *buf, u8 cap, u8 *n, const char *s)
{
	while (*s) {
		if (!put_ch(buf, cap, n, *s++)) return 0;
	}
	return 1;
}

u8 VfLog_FormatHeader(char *buf, u8 cap)
{
	const char *h = "kind,tick,seq,hb_mm,h_q16,vz_q16,az_q16,bias_q16,ready,valid,raw_p,comp_p,temp_raw,temp_tick,not_ready,read_fail,defer\n";
	u8 n = 0;

	if (!buf || !cap) return 0;
	if (!put_tag(buf, cap, &n, h)) return 0;
	return n;
}

u8 VfLog_Format(char *buf, u8 cap, const char *kind, u32 tick, u32 seq,
				s32 hb_mm, s32 h_q16, s32 vz_q16, s32 az_q16,
				s32 bias_q16, u8 ready, u8 valid,
				s32 raw_pressure, s32 comp_pressure, s32 raw_temp,
				u32 temp_tick, u32 not_ready, u32 read_fail,
				u32 defer_count)
{
	u8 n = 0;
	u8 hb = kind && kind[0] == 'H';

	if (!buf || !cap || !kind) return 0;
	if (!put_tag(buf, cap, &n, kind)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_u32(buf, cap, &n, tick)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_u32(buf, cap, &n, seq)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_s32(buf, cap, &n, hb_mm)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_s32(buf, cap, &n, h_q16)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_s32(buf, cap, &n, vz_q16)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_s32(buf, cap, &n, az_q16)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_s32(buf, cap, &n, bias_q16)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_u32(buf, cap, &n, ready)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_u32(buf, cap, &n, valid)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_s32(buf, cap, &n, hb ? raw_pressure : 0)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_s32(buf, cap, &n, hb ? comp_pressure : 0)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_s32(buf, cap, &n, hb ? raw_temp : 0)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_u32(buf, cap, &n, hb ? temp_tick : 0)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_u32(buf, cap, &n, hb ? not_ready : 0)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_u32(buf, cap, &n, hb ? read_fail : 0)) return 0;
	if (!put_ch(buf, cap, &n, ',')) return 0;
	if (!put_u32(buf, cap, &n, hb ? defer_count : 0)) return 0;
	if (!put_ch(buf, cap, &n, '\n')) return 0;
	return n;
}
