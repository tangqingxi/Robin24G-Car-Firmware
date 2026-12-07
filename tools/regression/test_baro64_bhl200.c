/*
 * 200 Hz BHL 高度/单路垂速主机回归（实际 BaroBhlDiag.c）。
 *
 * 覆盖：三路高度并行；只对 C_BARO64_BHL200_VZ_HEIGHT_CH 选中的高度
 * 做差分；压力样本之间每 5 ms 高度和垂速继续推进；200 Hz 阶跃顺序；
 * 5/10/20 Hz 高度数字 -3 dB；匀速抬升方向/响应；valid/恢复；帧/tx_drop。
 * 所有注释使用中文。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "BaroBhlDiag.h"
#include "FlightConfig.h"
#include "UserUart.h"

#if !C_BARO64_BHL200_DIAG
#error "本回归必须用 -DC_BARO64_BHL200_DIAG=1 构建"
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#if C_BARO64_BHL200_VZ_HEIGHT_CH == 0
#define TEST_CH_IDX 0
#elif C_BARO64_BHL200_VZ_HEIGHT_CH == 1
#define TEST_CH_IDX 1
#else
#define TEST_CH_IDX 2
#endif

#define BHL_ZERO_VALID  0x03u
#define BHL_RECOVERED   0x0Bu

volatile unsigned char uart_send_end = 1;
static char g_frame[256];
static int g_uart_ok = 1;
static int g_tx_ok;
static int g_tx_fail;
static int g_max_len;

u8 UartTrySend(unsigned char *d, unsigned char n)
{
	if (!g_uart_ok) {
		g_tx_fail++;
		return 0;
	}
	if (n < sizeof(g_frame)) {
		memcpy(g_frame, d, n);
		g_frame[n] = 0;
		if ((int)n > g_max_len) g_max_len = (int)n;
	}
	g_tx_ok++;
	return 1;
}

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static s32 cm_to_q16(double cm)
{
	return (s32)(cm * 65536.0 / 100.0);
}

static s32 q16_to_cm(s32 q16)
{
	s32 whole = q16 / 65536;
	s32 frac = q16 % 65536;
	s32 frac_cm;

	if (frac < 0) {
		u32 mag = (u32)(-(frac + 1)) + 1u;
		frac_cm = -(s32)((mag * 100u + 32768u) / 65536u);
	} else {
		frac_cm = (s32)(((u32)frac * 100u + 32768u) / 65536u);
	}
	return whole * 100 + frac_cm;
}

static void feed(u32 seq, u32 tick, s32 hb_q16, u8 flags)
{
	BaroBhlDiag_OnSample(tick, seq, 1013250, hb_q16, flags);
}

static void step(u32 tick)
{
	BaroBhlDiag_Step(tick);
}

static void get_h(s32 *h5, s32 *h10, s32 *h20)
{
	s32 hb;

	BaroBhlDiag_GetQ16(&hb, h5, h10, h20);
	(void)hb;
}

static s32 get_vz(u8 *ch)
{
	s32 vz;

	BaroBhlDiag_GetVzQ16(&vz, ch);
	return vz;
}

/* 取最后一帧字段；返回字段数。 */
static int frame_fields(char *out, int max)
{
	char buf[256];
	char *p;
	int n = 0;

	strncpy(buf, g_frame, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (p = strtok(buf, ","); p && n < max; p = strtok(NULL, ",")) {
		out[n++] = atoi(p);
	}
	return n;
}

int main(void)
{
	s32 h5, h10, h20;
	s32 h5a, h10a, h20a;
	s32 vz, vza;
	u32 tick;
	u8 ch;
	int n;
	int fails = 0;

	printf("BHL200 alpha: 5Hz=%d 10Hz=%d 20Hz=%d vz_ch=%d "
		   "vz_tau=%dms\n",
		   C_BARO64_BHL200_ALPHA5_Q16,
		   C_BARO64_BHL200_ALPHA10_Q16,
		   C_BARO64_BHL200_ALPHA20_Q16,
		   C_BARO64_BHL200_VZ_HEIGHT_CH,
		   (int)(1000.0f / (6.283185307f * C_BARO64_BHL200_VZ_FC_HZ)
				 + 0.5f));

	/* 1. 首个有效样本对齐；两个压力样本之间高度和垂速每 5 ms 推进。 */
	BaroBhlDiag_Init();
	g_uart_ok = 1;
	g_tx_ok = 0;
	g_tx_fail = 0;
	g_max_len = 0;
	feed(1, 120000, cm_to_q16(0.0), BHL_ZERO_VALID);
	step(120000);
	feed(2, 495000, cm_to_q16(100.0), BHL_ZERO_VALID);
	step(495000);
	get_h(&h5a, &h10a, &h20a);
	vza = get_vz(&ch);
	if (ch != C_BARO64_BHL200_VZ_HEIGHT_CH)
		fails += fail("vz channel mismatch");
	n = g_tx_ok;
	step(615000);
	step(735000);
	get_h(&h5, &h10, &h20);
	vz = get_vz(&ch);
	printf("between-samples: 5=%d->%d 10=%d->%d 20=%d->%d "
		   "selected=%d vz=%d->%d frames=%d\n",
		   q16_to_cm(h5a), q16_to_cm(h5), q16_to_cm(h10a),
		   q16_to_cm(h10), q16_to_cm(h20a), q16_to_cm(h20),
		   q16_to_cm(TEST_CH_IDX == 0 ? h5 : (TEST_CH_IDX == 1
											  ? h10 : h20)),
		   q16_to_cm(vza), q16_to_cm(vz), n);
	if (h5 == h5a || h10 == h10a || h20 == h20a)
		fails += fail("height did not update between pressure samples");
	if (vz == vza)
		fails += fail("vz did not update between pressure samples");
	if (g_tx_ok != n)
		fails += fail("frame sent without a new pressure sample");
	if (!(h5a < h10a && h10a < h20a))
		fails += fail("200 Hz height step order");
	if (vza == 0)
		fails += fail("vz did not respond to step");

	/* 2. 5/10/20 Hz 高度正弦在 200 Hz 下的数字 -3 dB。 */
	{
		const double fs = 200.0;
		const double amp = 100.0;
		const double freqs[3] = {5.0, 10.0, 20.0};
		const int skip = 100;
		const int measure = 400;

		for (int k = 0; k < 3; k++) {
			double f = freqs[k];
			double minv[3] = {1e9, 1e9, 1e9};
			double maxv[3] = {-1e9, -1e9, -1e9};
			double gain;
			s32 hh[3];
			u32 seq = 0;

			BaroBhlDiag_Init();
			for (n = 0; n < skip + measure; n++) {
				double x = amp * sin(2.0 * M_PI * f * n / fs);
				feed(++seq, 120000u * (u32)(n + 1), cm_to_q16(x),
					 BHL_ZERO_VALID);
				step(120000u * (u32)(n + 1));
				if (n < skip) continue;
				get_h(&hh[0], &hh[1], &hh[2]);
				for (int j = 0; j < 3; j++) {
					double y = (double)q16_to_cm(hh[j]);
					if (y < minv[j]) minv[j] = y;
					if (y > maxv[j]) maxv[j] = y;
				}
			}
			gain = (maxv[k] - minv[k]) / 2.0 / amp;
			printf("sine %.1f Hz gain=%.4f (%.2f dB)\n",
				   f, gain, 20.0 * log10(gain));
			if (fabs(gain - 0.7071) > 0.02)
				fails += fail("height sine -3 dB");
		}
	}

	/* 3. 匀速抬升：选中高度向上，垂速必须为正并跟上 20 cm/s。 */
	{
		const double rate = 20.0;
		const int steps = 600;          /* 3 s @ 200 Hz */
		u32 seq = 0;
		double t;

		BaroBhlDiag_Init();
		for (n = 0; n < steps; n++) {
			tick = 120000u * (u32)(n + 1);
			if (n % 3 == 0) {
				/* 约 64 Hz 压力样本；样本间保持 HB。 */
				t = (double)n * 0.005;
				feed(++seq, tick, cm_to_q16(rate * t),
					 BHL_ZERO_VALID);
			}
			step(tick);
		}
		get_h(&h5, &h10, &h20);
		vz = get_vz(&ch);
		printf("ramp 20cm/s: selected_h=%d cm vz=%d cm/s (ch=%d)\n",
			   q16_to_cm(TEST_CH_IDX == 0 ? h5
						  : (TEST_CH_IDX == 1 ? h10 : h20)),
			   q16_to_cm(vz), ch);
		if (vz <= 0 || vz < cm_to_q16(15.0) || vz > cm_to_q16(25.0))
			fails += fail("ramp vz direction/magnitude");
	}

	/* 4. valid=0 帧；恢复时高度对齐、垂速从零开始。 */
	BaroBhlDiag_Init();
	feed(1, 120000, cm_to_q16(50.0), 0x00u);
	step(120000);
	get_h(&h5, &h10, &h20);
	vz = get_vz(&ch);
	{
		char fields[16];
		int nf = frame_fields(fields, 16);

		printf("invalid frame fields=%d valid=%d vz=%d h5=%d\n",
			   nf, nf > 10 ? fields[10] : -1, q16_to_cm(vz),
			   q16_to_cm(h5));
		if (nf != 12 || fields[10] != 0 || h5 != 0 || vz != 0)
			fails += fail("invalid BHL200 frame");
	}
	feed(2, 240000, cm_to_q16(80.0), BHL_RECOVERED);
	step(240000);
	get_h(&h5, &h10, &h20);
	vz = get_vz(&ch);
	if (h5 != cm_to_q16(80.0) || h10 != cm_to_q16(80.0)
		|| h20 != cm_to_q16(80.0) || vz != 0)
		fails += fail("recovery align/vz zero");

	/* 5. 串口忙时 tx_drop 增长，之后帧携带丢帧数。 */
	BaroBhlDiag_Init();
	g_uart_ok = 0;
	feed(1, 120000, cm_to_q16(10.0), BHL_ZERO_VALID);
	step(120000);
	if (BaroBhlDiag_GetTxDrop() != 1)
		fails += fail("tx_drop did not increment");
	g_uart_ok = 1;
	feed(2, 240000, cm_to_q16(20.0), BHL_ZERO_VALID);
	step(240000);
	{
		char fields[16];
		int nf = frame_fields(fields, 16);

		if (nf != 12 || fields[11] != 1)
			fails += fail("frame tx_drop field");
	}

	printf("max BHL200 frame len=%d / UART_DATA_LEN=%d\n",
		   g_max_len, UART_DATA_LEN);
	if (g_max_len >= UART_DATA_LEN)
		fails += fail("frame too long");

	if (fails) return 1;
	printf("PASS baro64 bhl200 ch%d: between-sample height/vz 5ms steps, "
		   "200Hz height -3dB, ramp, valid/recovery, tx_drop\n",
		   C_BARO64_BHL200_VZ_HEIGHT_CH);
	return 0;
}
