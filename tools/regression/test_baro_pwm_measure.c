/*
 * 桨风压力测量 PM 帧主机回归。
 *
 * 覆盖：新 17 字段内容、PWM/温度/tick 对齐字段、丢帧计数和帧长度上限。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightConfig.h"
#include "BaroPwmMeasure.h"

#if !C_BARO_PWM_MEASURE
#error "本回归必须用 -DC_BARO_PWM_MEASURE=1 构建"
#endif

static char g_frame[256];
static int g_len;
static int g_send_ok = 1;

u8 UartTrySend(unsigned char *d, u8 n)
{
	if (!g_send_ok) return 0;
	if (n >= sizeof(g_frame)) return 0;
	memcpy(g_frame, d, n);
	g_frame[n] = 0;
	g_len = n;
	return 1;
}

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static s32 mm_q16(s32 mm)
{
	return (mm * 65536 + (mm >= 0 ? 500 : -500)) / 1000;
}

static int field(int idx, int base)
{
	char buf[256];
	char *tok[32];
	int n = 0;
	char *p;

	strncpy(buf, g_frame, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (p = strtok(buf, ","); p && n < 32; p = strtok(NULL, ",")) {
		tok[n++] = p;
	}
	if (n <= idx) return 0x7FFFFFFF;
	return (int)strtol(tok[idx], NULL, base);
}

int main(void)
{
	BaroMeasureSample s;
	u16 pwm[4] = {60, 61, 59, 60};
	u32 tick = 0x12345678u;
	u32 now = tick + 136u;  // 136 tick / 24 = 5 us

	memset(&s, 0, sizeof(s));
	s.tick = tick;
	s.sequence = 42;
	s.pressure_01pa = 1000000;
	s.raw_temp = 93000;
	s.temp_tick = 0x12345000u;

	BaroPwmMeasure_Init();
	BaroPwmMeasure_OnSample(now, &s, pwm, mm_q16(850), mm_q16(800),
							mm_q16(100), 3, 1);
	if (g_len == 0 || strncmp(g_frame, "PM,", 3) != 0)
		return fail("PM frame missing");
	if (g_len > 160) return fail("PM frame over 160 bytes");
	if (field(1, 16) != (int)tick) return fail("sample tick");
	if (field(2, 10) != 42) return fail("sequence");
	if (field(3, 10) != 1000000) return fail("pressure");
	if (field(4, 16) != (int)now) return fail("ctrl tick");
	if (field(5, 10) != 60 || field(8, 10) != 60) return fail("pwm");
	if (field(9, 10) != 850 || field(10, 10) != 800 || field(11, 10) != 100)
		return fail("hb/h/vz mm");
	if (field(12, 10) != 5) return fail("age_us");
	if (field(13, 10) != 0) return fail("drop");
	if (field(14, 10) != 0x33) return fail("flags");
	if (field(15, 10) != 93000) return fail("raw_temp");
	if (field(16, 16) != (int)0x12345000u) return fail("temp_tick");
	printf("PASS baro pwm measure frame: %d bytes, fields and alignment\n",
		   g_len);

	// 串口忙：上一帧未发就替换，累计丢帧应出现在下一帧。
	g_send_ok = 0;
	s.sequence = 43;
	BaroPwmMeasure_OnSample(now + 400u, &s, pwm, 0, 0, 0, 3, 1);
	s.sequence = 44;
	BaroPwmMeasure_OnSample(now + 800u, &s, pwm, 0, 0, 0, 3, 1);
	g_send_ok = 1;
	BaroPwmMeasure_Service();
	if (field(13, 10) != 1) return fail("drop counter");
	if (field(2, 10) != 44) return fail("newest sample kept");
	printf("PASS baro pwm measure drop: %u\n", BaroPwmMeasure_GetDrop());
	return 0;
}
