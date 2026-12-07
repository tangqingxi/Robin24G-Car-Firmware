/*
 * K3 200 Hz 估计器主机回归（实际 Baro200Est.c）。
 *
 * 覆盖：10/3 Hz Q16 系数、相邻压力样本之间每 5 ms 推进、10 Hz 高度
 * -3 dB、3 Hz 垂速 -3 dB、升降符号、跳拍实际 dt、首个有效/恢复对齐、
 * 失效清零和样本年龄。所有注释使用中文。
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "Baro200Est.h"
#include "FlightConfig.h"

#if !C_BARO64_K3_200
#error "本回归必须用 -DC_BARO64_K3_200=1 构建"
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define BHL_ZERO_VALID 0x03u
#define BHL_RECOVERED  0x0Bu
#define TEST_AMP_CM    100.0

volatile unsigned char uart_send_end = 1;
static u32 g_now;
static u32 g_seq;

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static s32 cm_to_q16(double cm)
{
	return (s32)(cm * 65536.0 / 100.0);
}

static double q16_to_cm(s32 q16)
{
	return (double)q16 * 100.0 / 65536.0;
}

static void feed(s32 hb_q16, u8 flags)
{
	Baro200Est_OnSample(g_now, ++g_seq, hb_q16, flags);
}

static void step(void)
{
	Baro200Est_Step(g_now);
}

static void next_tick(void)
{
	g_now += FLIGHT_PERIOD_TICKS;
}

static void get_hv(s32 *h, s32 *vz)
{
	Baro200Est_GetQ16(h, vz);
}

int main(void)
{
	s32 ah, av;
	s32 h, vz;
	s32 h0, vz0;
	double f;
	int fails = 0;

	Baro200Est_Init();
	Baro200Est_GetAlphaQ16(&ah, &av);
	printf("alpha 10Hz=%d 3Hz=%d\n", ah, av);
	if (ah != 17546 || av != 5890)
		fails += fail("default Q16 alpha");

	/* 1. 首个有效对齐；压力帧之间每 5 ms 继续推进。 */
	g_now = 1000000u;
	g_seq = 0;
	feed(cm_to_q16(0.0), BHL_ZERO_VALID);
	step();
	next_tick();
	feed(cm_to_q16(100.0), BHL_ZERO_VALID);
	step();
	get_hv(&h0, &vz0);
	next_tick();
	step();
	next_tick();
	step();
	get_hv(&h, &vz);
	printf("between frames: h=%d->%d mm vz=%d->%d mm/s\n",
		   (int)q16_to_cm(h0) * 10, (int)q16_to_cm(h) * 10,
		   (int)q16_to_cm(vz0) * 10, (int)q16_to_cm(vz) * 10);
	if (h == h0 || vz == vz0)
		fails += fail("estimator did not advance between frames");
	if (h <= 0 || vz <= 0)
		fails += fail("up step sign");

	/* 2. 跳拍：20 ms 实际 dt 的差分垂速显著小于按 5 ms 计算的值。 */
	Baro200Est_Init();
	g_now = 1000000u;
	g_seq = 0;
	feed(cm_to_q16(0.0), BHL_ZERO_VALID);
	step();
	g_now += 4 * FLIGHT_PERIOD_TICKS;
	feed(cm_to_q16(100.0), BHL_ZERO_VALID);
	step();
	g_now += 4 * FLIGHT_PERIOD_TICKS;  /* 20 ms 跳拍 */
	step();
	get_hv(&h, &vz);
	printf("skip dt: h=%d mm vz=%d mm/s\n",
		   (int)q16_to_cm(h) * 10, (int)q16_to_cm(vz) * 10);
	if (vz <= 0)
		fails += fail("skip dt sign");
	if (vz > cm_to_q16(300.0))
		fails += fail("skip dt not using actual interval");

	/* 3. 10 Hz 高度正弦：200 Hz 数字 -3 dB。 */
	{
		const double fs_control = 200.0;
		const double duration = 6.0;
		const double skip = 1.0;
		const int ticks = (int)(duration * fs_control);
		const int skip_ticks = (int)(skip * fs_control);
		double minh = 1e9, maxh = -1e9;
		int n;
		double t;

		Baro200Est_Init();
		g_now = 1000000u;
		g_seq = 0;
		for (n = 0; n < ticks; n++) {
			t = (double)n / fs_control;
			feed(cm_to_q16(TEST_AMP_CM
						   * sin(2.0 * M_PI * 10.0 * t)),
				 BHL_ZERO_VALID);
			step();
			if (n >= skip_ticks) {
				get_hv(&h, &vz);
				if (q16_to_cm(h) < minh) minh = q16_to_cm(h);
				if (q16_to_cm(h) > maxh) maxh = q16_to_cm(h);
			}
			next_tick();
		}
		f = (maxh - minh) / 2.0 / TEST_AMP_CM;
		printf("10Hz height gain=%.4f (%.2f dB)\n",
			   f, 20.0 * log10(f));
		if (fabs(f - 0.7071) > 0.03)
			fails += fail("10Hz height -3 dB");
	}

	/* 4. 3 Hz 垂速正弦：理想差分幅值 2πfA，3 Hz 低通 -3 dB。 */
	{
		const double fs_control = 200.0;
		const double duration = 6.0;
		const double skip = 1.5;
		const int ticks = (int)(duration * fs_control);
		const int skip_ticks = (int)(skip * fs_control);
		double minv = 1e9, maxv = -1e9;
		int n;
		double t;

		Baro200Est_Init();
		g_now = 1000000u;
		g_seq = 0;
		for (n = 0; n < ticks; n++) {
			t = (double)n / fs_control;
			feed(cm_to_q16(TEST_AMP_CM
						   * sin(2.0 * M_PI * 3.0 * t)),
				 BHL_ZERO_VALID);
			step();
			if (n >= skip_ticks) {
				get_hv(&h, &vz);
				if (q16_to_cm(vz) < minv) minv = q16_to_cm(vz);
				if (q16_to_cm(vz) > maxv) maxv = q16_to_cm(vz);
			}
			next_tick();
		}
		f = (maxv - minv) / 2.0
			/ (2.0 * M_PI * 3.0 * TEST_AMP_CM);
		printf("3Hz vz gain=%.4f (%.2f dB)\n",
			   f, 20.0 * log10(f));
		if (fabs(f - 0.7071) > 0.05)
			fails += fail("3Hz vz -3 dB");
	}

	/* 5. 失效清零、恢复对齐、年龄。 */
	Baro200Est_Init();
	g_now = 1000000u;
	g_seq = 0;
	feed(cm_to_q16(50.0), 0x00u);
	step();
	get_hv(&h, &vz);
	if (h != 0 || vz != 0)
		fails += fail("invalid not cleared");
	if (Baro200Est_GetControl(g_now, &h, &vz, NULL))
		fails += fail("invalid reported ready");
	next_tick();
	feed(cm_to_q16(80.0), BHL_RECOVERED);
	step();
	get_hv(&h, &vz);
	printf("recover: h=%d mm vz=%d mm/s\n",
		   (int)q16_to_cm(h) * 10, (int)q16_to_cm(vz) * 10);
	if (h != cm_to_q16(80.0) || vz != 0)
		fails += fail("recover align clearance");
	if (!Baro200Est_GetControl(g_now, &h, &vz, NULL))
		fails += fail("recover not ready");
	g_now += (C_BARO_MAX_AGE_MS + 100u) * FLIGHT_TICKS_PER_MS;
	if (Baro200Est_GetControl(g_now, &h, &vz, NULL))
		fails += fail("age not enforced");

	if (fails) return 1;
	printf("PASS baro200 est: alpha 17546/5890, between-frame 5ms, "
		   "-3dB, sign, skip dt, recovery, age\n");
	return 0;
}
