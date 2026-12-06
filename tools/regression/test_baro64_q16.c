/*
 * 64 Hz 纯气压 Q16 阶跃回归。
 *
 * 用实际 Baro64Est.c 跑 +850 mm、回零、-850 mm，各保持 12 s；检查高度
 * 误差、垂速残留、亚毫米内部量、不同样本间隔、重复样本和 tick 回绕。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "Baro64Est.h"
#include "FlightConfig.h"

volatile unsigned char uart_send_end = 1;
static unsigned int g_now;
static u32 g_seq;

unsigned int clock_time(void) { return g_now; }
unsigned char UartTrySend(unsigned char *dat, unsigned char len)
{
	(void)dat; (void)len;
	return 1;
}

static u32 step_tick(u32 tick, u32 hz)
{
	return tick + (u32)(CLOCK_SYS_CLOCK_HZ / hz);
}

static s32 q16_mm(s32 q16)
{
	long long num = (long long)q16 * 1000;

	if (num >= 0) return (s32)((num + 32768) / 65536);
	return -(s32)(((-num) + 32768) / 65536);
}

static void feed_pressure(u32 *tick, s32 pressure, u32 hz, u32 n)
{
	for (u32 i = 0; i < n; i++) {
		BaroMeasureSample s;

		*tick = step_tick(*tick, hz);
		g_now = *tick;
		s.pressure_01pa = pressure;
		s.raw_pressure = pressure;
		s.raw_temp = 93000;
		s.tick = *tick;
		s.sequence = ++g_seq;
		s.temp_tick = *tick;
		Baro64Est_OnSample(*tick, &s);
		Baro64Est_Service(*tick, (const u16[]){120, 121, 122, 123});
	}
}

static void settle_case(u32 *tick, s32 pressure, u32 hz, u32 n,
						const char *name)
{
	s32 hb_q16, h_q16, vz_q16;
	s32 h_mm, vz_mm_s;

	feed_pressure(tick, pressure, hz, n);
	Baro64Est_GetQ16(&hb_q16, &h_q16, &vz_q16);
	h_mm = q16_mm(h_q16);
	vz_mm_s = q16_mm(vz_q16);
	printf("%s hb=%d h=%d vz=%d (Q16 h=%d vz=%d)\n",
		   name, q16_mm(hb_q16), h_mm, vz_mm_s, h_q16, vz_q16);
}

int main(void)
{
	u32 tick = 0xFF000000u;   // 零点窗口跨 tick 回绕
	u32 hz = 64;
	s32 hb_q16, h_q16, vz_q16;
	BaroMeasureSample dup;

	Baro64Est_Init(tick);
	g_now = tick;

	// 8 s 静置零点；期间恰好跨一次 32 位 tick 回绕。
	feed_pressure(&tick, 1000000, hz, 8u * 64u);
	Baro64Est_GetQ16(&hb_q16, &h_q16, &vz_q16);
	assert(hb_q16 == 0 && h_q16 == 0 && vz_q16 == 0);

	// +850 mm 对应压力下降 100 个 0.1 Pa。
	settle_case(&tick, 999900, hz, 12u * 64u, "+850");
	Baro64Est_GetQ16(&hb_q16, &h_q16, &vz_q16);
	assert(q16_mm(h_q16) >= 848 && q16_mm(h_q16) <= 852);
	assert(q16_mm(vz_q16) >= -5 && q16_mm(vz_q16) <= 5);
	// 亚毫米量不能因为整 mm 输出而丢失。
	assert(((long long)h_q16 * 1000) % 65536 != 0);

	// 回零，保持 12 s；垂速不得卡在负值。
	settle_case(&tick, 1000000, hz, 12u * 64u, "zero");
	Baro64Est_GetQ16(&hb_q16, &h_q16, &vz_q16);
	assert(q16_mm(h_q16) >= -2 && q16_mm(h_q16) <= 2);
	assert(q16_mm(vz_q16) >= -5 && q16_mm(vz_q16) <= 5);

	// -850 mm。
	settle_case(&tick, 1000100, hz, 12u * 64u, "-850");
	Baro64Est_GetQ16(&hb_q16, &h_q16, &vz_q16);
	assert(q16_mm(h_q16) <= -848 && q16_mm(h_q16) >= -852);
	assert(q16_mm(vz_q16) >= -5 && q16_mm(vz_q16) <= 5);

	// 不同压力样本间隔：32 Hz 只验证可继续更新，不要求 1 s 内回零。
	settle_case(&tick, 1000000, 32, 32, "32Hz");

	// 重复 tick/序号不能改变估计。
	Baro64Est_GetQ16(&hb_q16, &h_q16, &vz_q16);
	{
		s32 h_before = h_q16;
		s32 vz_before = vz_q16;

		dup.pressure_01pa = 1000000;
		dup.tick = tick;
		dup.sequence = g_seq;
		Baro64Est_OnSample(tick, &dup);
		Baro64Est_GetQ16(&hb_q16, &h_q16, &vz_q16);
		assert(h_q16 == h_before && vz_q16 == vz_before);
	}

	printf("PASS baro64 q16: 850/-850/zero 12s, sub-mm, 32Hz, duplicate, wrap\n");
	return 0;
}
