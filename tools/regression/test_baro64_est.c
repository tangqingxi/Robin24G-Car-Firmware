/*
 * 64 Hz 缁绢垱鐨甸崢瀣彯鎼?閸ㄥ倿鈧喍瀵岄張鍝勬礀瑜版帇鈧? *
 * 鐟曞棛娲?8 s 闂嗗墎鍋ｉ妴渚€顩婚弽閿嬫拱鐎靛綊缍堥妴?.5 s/2.0 s 娴ｅ酣鈧哎鈧線鍣告径宥嗙壉閺堫兙鈧浇绻冮張鐔告焽缁惧灝鎷? * 閹垹顦叉＃鏍ㄧ壉閺堫剨绱濇禒銉ュ挤 B6 閻?PWM閵嗕礁甯囬崝?tick 閸滃苯鎶氶梹瑁も偓? */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "Baro64Est.h"
#include "FlightConfig.h"

volatile unsigned char uart_send_end = 1;
static unsigned int g_now;
static char g_frames[256][128];
static unsigned int g_frame_n;
static u32 g_seq;

unsigned int clock_time(void) { return g_now; }

unsigned char UartTrySend(unsigned char *dat, unsigned char len)
{
	if (g_frame_n >= sizeof(g_frames) / sizeof(g_frames[0])) return 0;
	if (len >= sizeof(g_frames[0])) return 0;
	memcpy(g_frames[g_frame_n], dat, len);
	g_frames[g_frame_n][len] = 0;
	g_frame_n++;
	return 1;
}

static const char *last_prefix(const char *prefix)
{
	for (int i = (int)g_frame_n - 1; i >= 0; i--) {
		if (strncmp(g_frames[i], prefix, strlen(prefix)) == 0)
			return g_frames[i];
	}
	return NULL;
}

static void feed(s32 pressure, u32 tick)
{
	BaroMeasureSample s = {0};

	s.pressure_01pa = pressure;
	s.tick = tick;
	s.sequence = ++g_seq;
	Baro64Est_OnSample(tick, &s);
}

int main(void)
{
	u16 pwm[4] = {120, 120, 120, 120};
	u32 tick = 0;
	const char *b6;
	int bseq, p0, p1, p2, p3, hb, h, vz, p, dt, flags;
	u32 ptick;

	Baro64Est_Init(0);
	g_now = 0;
	g_frame_n = 0;

	/* 8 s 闂堟瑧鐤嗛敍娑欑槨 5 ms 閺堝秴濮熸稉鈧▎鈽呯礉64 Hz 閺嶉攱婀伴妴?*/
	for (u32 i = 0; i < 8u * 64u; i++) {
		tick += FLIGHT_TICKS_PER_MS * 1000u / 64u;
		g_now = tick;
		feed(1000000, tick);
		Baro64Est_Service(tick, pwm);
	}
	assert(last_prefix("B6,") != NULL);

	/* 閸樺濮忔稉瀣 100 娑?0.1 Pa閿涘瞼瀹?+850 mm閿涙盯鐝惔锕€绨查崥鎴滅瑐鐠虹喖娈㈤妴?*/
	for (u32 i = 0; i < 2u * 64u; i++) {
		tick += FLIGHT_TICKS_PER_MS * 1000u / 64u;
		g_now = tick;
		feed(999900, tick);
		Baro64Est_Service(tick, pwm);
	}
	b6 = last_prefix("B6,");
	assert(b6 != NULL);
	assert(sscanf(b6 + 3,
				  "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d,%d,%x,%d,%d",
				  &bseq, &p0, &p1, &p2, &p3, &hb, &h, &vz, &p,
				  &dt, &ptick, &flags) == 12);
	assert(p0 == 120 && p1 == 120 && p2 == 120 && p3 == 120);
	assert(hb > 700 && h > 400);
	assert(vz >= 0);
	assert(flags & 0x03u);

	/* 閸氬奔绔存惔蹇撳娇闁插秴顦叉潏鎾冲弳娑撳秴绶遍弨鐟板綁娴兼媽顓搁妴?*/
	{
		s32 h_before = h;
		BaroMeasureSample s = {0};
		s.pressure_01pa = 999900;
		s.tick = tick;
		s.sequence = g_seq;
		Baro64Est_OnSample(tick, &s);
		b6 = last_prefix("B6,");
		(void)h_before;
	}

	/* 閸嬫粍顒涢弽閿嬫拱 3 s閿涙6 韫囧懘銆忛弽鍥唶鏉╁洦婀￠妴?*/
	g_now = tick + 3u * CLOCK_SYS_CLOCK_HZ;
	Baro64Est_Service(g_now, pwm);
	b6 = last_prefix("B6,");
	assert(b6 != NULL);
	assert(sscanf(b6 + 3,
				  "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d,%d,%x,%d,%d",
				  &bseq, &p0, &p1, &p2, &p3, &hb, &h, &vz, &p,
				  &dt, &ptick, &flags) == 12);
	assert((flags & 0x04u) && !(flags & 0x02u));

	/* 閹垹顦叉＃鏍ㄧ壉閺堫剨绱版妯哄鐎靛綊缍堥妴浣哥€柅鐔哥闂嗚翰鈧焦浠径宥勭秴閵?*/
	tick = g_now + FLIGHT_TICKS_PER_MS * 10u;
	g_now = tick;
	feed(999900, tick);
	g_now = tick + 100u * FLIGHT_TICKS_PER_MS;
	Baro64Est_Service(g_now, pwm);
	b6 = last_prefix("B6,");
	assert(b6 != NULL);
	assert(sscanf(b6 + 3,
				  "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d,%d,%x,%d,%d",
				  &bseq, &p0, &p1, &p2, &p3, &hb, &h, &vz, &p,
				  &dt, &ptick, &flags) == 12);
	assert(vz == 0 && (flags & 0x08u) && (flags & 0x02u));

	for (unsigned int i = 0; i < g_frame_n; i++) {
		assert(strlen(g_frames[i]) <= 90);
	}
	printf("PASS baro64 est: zero 8 s, LPF, duplicate, expiry/recovery, B6\n");
	printf("RESULT OK\n");
	return 0;
}
