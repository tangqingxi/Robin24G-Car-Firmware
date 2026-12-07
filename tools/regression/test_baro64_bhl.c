/*
 * 64 Hz 气压低通 BHL 主机回归（实际 BaroBhlDiag.c + Baro64Est.c）。
 *
 * 覆盖：BHL 字段/单位/有效标志、零点后首个有效样本三路对齐、
 * 重复样本跳过、超时恢复重新对齐、阶跃响应 5<10<20 Hz、
 * 三档各自 -3 dB 正弦增益、非阻塞发送 tx_drop 和最坏帧长。
 * 所有代码注释使用中文。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "BaroBhlDiag.h"
#include "FlightConfig.h"

#define TEST_AMP_Q16 65536
#define TEST_TICK_STEP (CLOCK_SYS_CLOCK_HZ / C_BARO_SAMPLE_HZ)

volatile unsigned char uart_send_end = 1;
static char g_frame[256];
static int g_len;
static int g_busy;
static int g_frames;

unsigned int clock_time(void) { return 0; }

unsigned char UartTrySend(unsigned char *dat, unsigned char len)
{
	if (g_busy) return 0;
	if (len >= sizeof(g_frame)) return 0;
	memcpy(g_frame, dat, len);
	g_frame[len] = 0;
	g_len = len;
	g_frames++;
	return 1;
}

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static s32 cm_q16(s32 cm)
{
	return (cm * 65536 + (cm >= 0 ? 50 : -50)) / 100;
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

typedef struct {
	unsigned long seq;
	unsigned long tick;
	long p;
	long hb;
	long h5;
	long h10;
	long h20;
	unsigned long valid;
	unsigned long drop;
} BhlFrame;

static int parse_bhl(BhlFrame *f)
{
	char buf[256];
	char *tok[12];
	int n = 0;
	char *p;

	strncpy(buf, g_frame, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (p = strtok(buf, ","); p && n < 12; p = strtok(NULL, ",")) {
		tok[n++] = p;
	}
	if (n != 10 || strcmp(tok[0], "BHL")) return 0;
	f->seq = strtoul(tok[1], NULL, 10);
	f->tick = strtoul(tok[2], NULL, 16);
	f->p = strtol(tok[3], NULL, 10);
	f->hb = strtol(tok[4], NULL, 10);
	f->h5 = strtol(tok[5], NULL, 10);
	f->h10 = strtol(tok[6], NULL, 10);
	f->h20 = strtol(tok[7], NULL, 10);
	f->valid = strtoul(tok[8], NULL, 10);
	f->drop = strtoul(tok[9], NULL, 10);
	return 1;
}

static int check_frame(unsigned long seq, unsigned long tick, long p,
					   long hb, long h5, long h10, long h20,
					   unsigned long valid, unsigned long drop)
{
	BhlFrame f;

	if (!parse_bhl(&f)) return fail("BHL parse");
	if (f.seq != seq || f.tick != tick || f.p != p || f.hb != hb
		|| f.h5 != h5 || f.h10 != h10 || f.h20 != h20
		|| f.valid != valid || f.drop != drop) {
		printf("FAIL frame: %s", g_frame);
		return 1;
	}
	return 0;
}

static void feed(u32 tick, u32 seq, s32 hb_q16, u8 flags)
{
	BaroBhlDiag_OnSample(tick, seq, 1013250, hb_q16, flags);
}

static int test_frame_and_step(void)
{
	s32 hb, h5, h10, h20;
	int before;

	BaroBhlDiag_Init();
	/* 零点前：valid=0，三个低通输出 0。 */
	feed(0x1000, 1, 0, 0x00);
	if (check_frame(1, 0x1000, 1013250, 0, 0, 0, 0, 0, 0))
		return 1;
	/* 首个有效样本：三路统一用同一 HB 初始化。 */
	feed(0x2000, 2, cm_q16(10), 0x03);
	if (check_frame(2, 0x2000, 1013250, 10, 10, 10, 10, 1, 0))
		return 1;
	/* 阶跃到 850 mm，一次采样后 5/10/20 Hz 应由慢到快。 */
	feed(0x3000, 3, cm_q16(85), 0x03);
	BaroBhlDiag_GetQ16(&hb, &h5, &h10, &h20);
	printf("step hb=%ld h5=%ld h10=%ld h20=%ld\n",
		   (long)q16_to_cm(hb), (long)q16_to_cm(h5),
		   (long)q16_to_cm(h10), (long)q16_to_cm(h20));
	if (!(h5 < h10 && h10 < h20 && h20 < hb))
		return fail("step order not slow-to-fast");
	/* 重复样本不更新、不发帧。 */
	before = g_frames;
	feed(0x3000, 3, cm_q16(0), 0x03);
	if (g_frames != before) return fail("duplicate not skipped");
	/* 超时恢复：三路重新对齐到新 HB。 */
	feed(0x4000, 4, cm_q16(20), 0x0B);
	BaroBhlDiag_GetQ16(&hb, &h5, &h10, &h20);
	if (h5 != hb || h10 != hb || h20 != hb)
		return fail("recover not realigned");
	return 0;
}

static int test_tx_drop(void)
{
	BaroBhlDiag_Init();
	feed(0x1000, 1, 0, 0x03);
	g_busy = 1;
	feed(0x2000, 2, 0, 0x03);
	if (BaroBhlDiag_GetTxDrop() != 1) return fail("tx_drop not counted");
	g_busy = 0;
	feed(0x3000, 3, 0, 0x03);
	/* seq 2 被丢，seq 3 帧的 drop=1。 */
	if (check_frame(3, 0x3000, 1013250, 0, 0, 0, 0, 1, 1))
		return 1;
	return 0;
}

static int test_worst_length(void)
{
	BaroBhlDiag_Init();
	BaroBhlDiag_OnSample(0xFFFFFFFFu, 0xFFFFFFFFu, -2147483647,
						 0x7FFFFFFF, 0x03);
	BaroBhlDiag_GetQ16(NULL, NULL, NULL, NULL);
	(void)BaroBhlDiag_GetTxDrop();
	printf("worst frame len=%d\n", g_len);
	if (g_len >= 128) return fail("worst frame exceeds 128");
	return 0;
}

static int test_sine_gain(s32 fc_hz, int which)
{
	u32 tick = 0;
	u32 seq = 1;
	s32 out;
	s32 min = 0x7FFFFFFF;
	s32 max = -0x7FFFFFFF;
	s32 hb, h5, h10, h20;
	int n;

	BaroBhlDiag_Init();
	feed(tick, seq++, 0, 0x03);       // 首个有效样本对齐到 0
	tick += TEST_TICK_STEP;
	for (n = 0; n < 64 * 10; n++) {
		double s = sin(2.0 * 3.141592653589793 * fc_hz * n / 64.0);
		feed(tick, seq++, (s32)(TEST_AMP_Q16 * s), 0x03);
		tick += TEST_TICK_STEP;
		BaroBhlDiag_GetQ16(&hb, &h5, &h10, &h20);
		if (n >= 64 * 5) {
			out = which == 5 ? h5 : (which == 10 ? h10 : h20);
			if (out < min) min = out;
			if (out > max) max = out;
		}
	}
	{
		double gain = (double)(max - min) / (2.0 * TEST_AMP_Q16);
		double db = 20.0 * log10(gain);
		printf("sine %ld Hz gain=%.4f dB=%.2f min=%ld max=%ld\n",
			   (long)fc_hz, gain, db, (long)min, (long)max);
		if (gain < 0.65 || gain > 0.76)
			return fail("sine gain not -3 dB");
	}
	return 0;
}

int main(void)
{
	printf("BHL Q16 alpha: 5Hz=%d 10Hz=%d 20Hz=%d\n",
		   C_BARO64_BHL_ALPHA5_Q16, C_BARO64_BHL_ALPHA10_Q16,
		   C_BARO64_BHL_ALPHA20_Q16);
	if (test_frame_and_step()) return 1;
	if (test_tx_drop()) return 1;
	if (test_worst_length()) return 1;
	if (test_sine_gain(5, 5)) return 1;
	if (test_sine_gain(10, 10)) return 1;
	if (test_sine_gain(20, 20)) return 1;
	printf("PASS baro64 bhl: frame, units, valid, step, -3dB, tx_drop, len\n");
	return 0;
}
