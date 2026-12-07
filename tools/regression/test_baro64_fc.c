/*
 * Baro64Est 截止频率阶跃回归（主机侧，实际 Baro64Est.c）。
 *
 * 8 s 零点 + 0.5 s 基线后给 -100×0.1 Pa 压力阶跃（对应 +850 mm HB），
 * 打印 1/2/5 s 的滤波高度和垂速；用于对照改动前后默认响应，以及
 * 临时改 C_BARO64_K3_HEIGHT_FC_HZ / C_BARO64_VZ_FC_HZ 后各滤波器
 * 的响应变化。不是飞控固件路径。
 * 所有代码注释使用中文。
 */
#include <stdio.h>
#include <string.h>

#include "Baro64Est.h"
#include "BaroMeasure.h"
#include "FlightConfig.h"

#if !C_BARO64_K3_ANY
#error "本回归必须用 K3 构建以走 3000 ms 高度滤波路径"
#endif

#define TEST_TICK_STEP  (CLOCK_SYS_CLOCK_HZ / C_BARO_SAMPLE_HZ)
#define TEST_BASELINE   1013250
#define TEST_STEP       1013150

volatile unsigned char uart_send_end = 1;
static unsigned int g_now;
static u32 g_seq;

unsigned int clock_time(void) { return g_now; }

unsigned char UartTrySend(unsigned char *dat, unsigned char len)
{
	(void)dat;
	(void)len;
	return 1;
}

static void feed(s32 pressure, u32 tick)
{
	BaroMeasureSample s;

	memset(&s, 0, sizeof(s));
	s.pressure_01pa = pressure;
	s.tick = tick;
	s.sequence = ++g_seq;
	g_now = tick;
	Baro64Est_OnSample(tick, &s);
}

int main(void)
{
	u32 tick = 0;
	s32 hb_q16, h_q16, vz_q16;
	s32 h1 = 0, h2 = 0, h5 = 0;
	s32 vz1 = 0, vz2 = 0, vz5 = 0;

	Baro64Est_Init(0);
	/* 8 s 零点窗口 + 0.5 s 基线。 */
	for (int i = 0; i < C_BARO_SAMPLE_HZ * 8; i++) {
		feed(TEST_BASELINE, tick);
		tick += TEST_TICK_STEP;
	}
	for (int i = 0; i < C_BARO_SAMPLE_HZ / 2; i++) {
		feed(TEST_BASELINE, tick);
		tick += TEST_TICK_STEP;
	}

	printf("height_fc_hz=%.8f vz_fc_hz=%.8f\n",
		   (double)C_BARO64_K3_HEIGHT_FC_HZ,
		   (double)C_BARO64_VZ_FC_HZ);

	for (int second = 1; second <= 5; second++) {
		for (int i = 0; i < C_BARO_SAMPLE_HZ; i++) {
			feed(TEST_STEP, tick);
			tick += TEST_TICK_STEP;
		}
		if (second == 1 || second == 2 || second == 5) {
			s32 h;
			s32 vz;

			Baro64Est_GetQ16(&hb_q16, &h_q16, &vz_q16);
			(void)hb_q16;
			h = Baro64Est_Q16ToMM(h_q16);
			vz = Baro64Est_Q16ToMM(vz_q16);
			if (second == 1) { h1 = h; vz1 = vz; }
			else if (second == 2) { h2 = h; vz2 = vz; }
			else { h5 = h; vz5 = vz; }
			printf("t=%ds h=%ld mm vz=%ld mm/s\n", second,
				   (long)h, (long)vz);
		}
	}

	/* 默认值与改动前实际 Baro64Est.c 的阶跃响应一致。 */
#if !defined(TEST_FC_HEIGHT_FAST) && !defined(TEST_FC_VZ_FAST)
	if (h1 != 245 || h2 != 419 || h5 != 695
		|| vz1 != 94 || vz2 != 124 || vz5 != 89) {
		printf("FAIL default step response changed\n");
		return 1;
	}
#elif defined(TEST_FC_HEIGHT_FAST)
	/* 高度截止频率提高后，高度响应必须变快。 */
	if (h1 == 245 && h2 == 419 && h5 == 695) {
		printf("FAIL height fc did not change response\n");
		return 1;
	}
#else
	/* 垂速截止频率提高后，高度不变、垂速响应必须变快。 */
	if (h1 != 245 || h2 != 419 || h5 != 695) {
		printf("FAIL vz fc changed height response\n");
		return 1;
	}
	if (vz1 == 94 && vz2 == 124 && vz5 == 89) {
		printf("FAIL vz fc did not change response\n");
		return 1;
	}
#endif
	return 0;
}
