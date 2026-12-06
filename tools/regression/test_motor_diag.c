/*
 * 电机振动高度诊断主机回归。
 *
 * 覆盖：正常 200 Hz IMU/4 Hz 压力输入、AB 有效、BH/BI/BM/BS/BT 帧、
 * 实际 PWM 进入 BM、AZ 窗样本计数、BI 的 v_baro 未提供位、压力重复
 * 样本去重和停止压力后的过期行为。
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "MotorDiag.h"
#include "AlphaBetaAlt.h"
#include "FlightTuning.h"

#define DT_TICKS 120000u
#define BARO_EVERY 50u
#define CLOCK_HZ 24000000u

volatile unsigned char uart_send_end = 1;
static unsigned int g_now;
static char g_frames[4096][128];
static unsigned int g_frame_n;
static unsigned int g_seq;

unsigned int clock_time(void)
{
	return g_now;
}

unsigned char UartTrySend(unsigned char *dat, unsigned char len)
{
	if (g_frame_n >= sizeof(g_frames) / sizeof(g_frames[0])) return 0;
	if (len >= sizeof(g_frames[0])) return 0;
	memcpy(g_frames[g_frame_n], dat, len);
	g_frames[g_frame_n][len] = 0;
	g_frame_n++;
	return 1;
}

static euler_q_t g_q = {{32768, 0, 0, 0}};
static s32 g_acc[3] = {0, 0, 1000};
static s32 g_pre_z = 1002;
static s16 g_raw_z = -1001;
static s32 g_gyr[3] = {0, 0, 0};

static void step_imu(void)
{
	MotorDiag_OnImu(g_now, g_now, DT_TICKS, &g_q, g_acc,
					g_pre_z, g_raw_z, g_gyr, 1, 1, 0);
	g_now += DT_TICKS;
}

static void step_baro(u32 seq, s32 pressure)
{
	MotorDiag_OnBaro(g_now, g_now, seq, 1390000, pressure, 93000, g_now, 1);
}

static void step_service(u16 pwm[4], u8 armed)
{
	MotorDiag_Service(g_now, g_now - DT_TICKS, 0, pwm, armed);
}

static int count_prefix(const char *prefix)
{
	unsigned int i;
	int n = 0;

	for (i = 0; i < g_frame_n; i++) {
		if (strncmp(g_frames[i], prefix, strlen(prefix)) == 0) n++;
	}
	return n;
}

static const char *last_prefix(const char *prefix)
{
	int i;

	for (i = (int)g_frame_n - 1; i >= 0; i--) {
		if (strncmp(g_frames[i], prefix, strlen(prefix)) == 0)
			return g_frames[i];
	}
	return NULL;
}

static void run_seconds(u32 seconds, u16 pwm[4], u8 armed, u8 feed_baro)
{
	u32 n = seconds * (CLOCK_HZ / DT_TICKS);
	u32 i;

	for (i = 0; i < n; i++) {
		step_imu();
		if (feed_baro && (i % BARO_EVERY) == 0) {
			step_baro(++g_seq, 1000000);
		}
		step_service(pwm, armed);
	}
}

int main(void)
{
	u16 pwm[4] = {0, 0, 0, 0};
	const char *bh;
	const char *bm;
	const char *bs;
	unsigned int p0, p1, p2, p3, az_n, flags;
	int az_raw;
	int az_used;
	int seq;
	u32 hb_n_before;
	u32 hb_n_after;

	MotorDiag_Init();
	g_now = 1000000u;
	g_frame_n = 0;

	/* 16 s 停转：32 个压力点置零 + 5 s 静置零偏，随后 AB 应有效。 */
	run_seconds(16, pwm, 0, 1);
	bh = last_prefix("BH,");
	assert(bh != NULL);
	assert((unsigned)strtoul(strrchr(bh, ',') + 1, NULL, 10) & 0x01u);

	/* 10 s 怠速：PWM 必须进入 BM，AZ 窗应有样本。 */
	pwm[0] = 120;
	pwm[1] = 120;
	pwm[2] = 120;
	pwm[3] = 120;
	run_seconds(10, pwm, 1, 1);
	bm = last_prefix("BM,");
	assert(bm != NULL);
	assert(sscanf(bm + 3, "%*[^,],%d,%u,%u,%u,%u,%d,%d,%u,%u",
				  &seq, &p0, &p1, &p2, &p3,
				  &az_raw, &az_used, &az_n, &flags) == 9);
	assert(p0 == 120 && p1 == 120 && p2 == 120 && p3 == 120);
	assert(az_n > 0 && (flags & 0x04u));
#if !C_HEIGHT_EST_Z_DIAG
	{
		const char *bz = last_prefix("BZ,");
		int bseq, az_live, az_ref, ax, ay, az, roll, pitch;
		unsigned lz_n, rf_n, bz_flags;

		assert(bz != NULL);
		assert(sscanf(bz + 3, "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u",
					  &bseq, &az_live, &az_ref, &ax, &ay, &az,
					  &roll, &pitch, &lz_n, &rf_n, &bz_flags) == 11);
		assert((bz_flags & 0x01u) && (bz_flags & 0x02u) && (bz_flags & 0x04u));
		assert(lz_n > 0 && rf_n > 0);
		assert(abs(ax) <= 2 && abs(ay) <= 2 && abs(az - 1000) <= 2);
		assert(abs(roll) <= 2 && abs(pitch) <= 2);
		assert(strlen(bz) <= 96);
		{
			int commas = 0;
			const char *q;

			for (q = bz; *q; q++) if (*q == ',') commas++;
			assert(commas == 12);   /* BZ 共 13 个字段。 */
		}
	}
#else
	{
		const char *b3 = last_prefix("B3,");
		int bseq, p0, p1, p2, p3, rmean, pmean, nmean;
		int rmin, rmax, zn, b3_flags;

		assert(b3 != NULL);
		assert(sscanf(b3 + 3,
					  "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
					  &bseq, &p0, &p1, &p2, &p3, &rmean, &pmean, &nmean,
					  &rmin, &rmax, &zn, &b3_flags) == 12);
		assert(zn > 0 && (b3_flags & 0x01u) && (b3_flags & 0x02u));
		assert(abs(rmean + 1001) <= 1);   /* raw 保留芯片坐标。 */
		assert(abs(pmean - 1002) <= 1);
		assert(abs(nmean - 1000) <= 1);
		assert(rmin == -1001 && rmax == -1001);
		assert(strlen(b3) <= 88);
		{
			int commas = 0;
			const char *q;

			for (q = b3; *q; q++) if (*q == ',') commas++;
			assert(commas == 13);   /* B3 共 14 个字段。 */
		}
	}
#endif
	assert(count_prefix("BI,") > 0);
	assert(strstr(last_prefix("BI,"), ",0,") != NULL);

	/* 先等一帧当前统计，避免把上一秒的正常压力样本算进比较。 */
	run_seconds(1.2, pwm, 1, 0);
	/* 重复压力序号不能增加 HB 次数。 */
	bs = last_prefix("BS,");
	assert(bs != NULL);
	{
		unsigned tick, zseq, zero_n, zr, imu, bias, cal, azn, hbn;
		unsigned over5, missed, drop;

		assert(sscanf(bs + 3,
					  "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
					  &tick, &zseq, &zero_n, &zr, &imu, &bias,
					  &cal, &azn, &hbn, &over5, &missed, &drop) == 12);
		hb_n_before = hbn;
	}
	step_baro(g_seq, 1000000);
	step_baro(g_seq, 1000000);
	run_seconds(2, pwm, 1, 0);
	bs = last_prefix("BS,");
	assert(bs != NULL);
	{
		unsigned tick, zseq, zero_n, zr, imu, bias, cal, azn, hbn;
		unsigned over5, missed, drop;

		assert(sscanf(bs + 3,
					  "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
					  &tick, &zseq, &zero_n, &zr, &imu, &bias,
					  &cal, &azn, &hbn, &over5, &missed, &drop) == 12);
		hb_n_after = hbn;
	}
	assert(hb_n_after == hb_n_before);

	/* 停止压力 3 s：BH 必须清 valid 并置过期位。 */
	run_seconds(3, pwm, 1, 0);
	bh = last_prefix("BH,");
	assert(bh != NULL);
	flags = (unsigned)strtoul(strrchr(bh, ',') + 1, NULL, 10);
	assert(!(flags & 0x01u) && (flags & 0x10u));

	for (u32 fi = 0; fi < g_frame_n; fi++) {
		assert(strlen(g_frames[fi]) <= 88);   /* 目标板帧缓冲 89 字节。 */
	}
	assert(count_prefix("BP,") > 0);
	{
		const char *bp = last_prefix("BP,");
		int commas = 0;
		const char *q;

		assert(bp != NULL);
		for (q = bp; *q; q++) if (*q == ',') commas++;
		assert(commas == 9);   /* BP 共 10 个字段。 */
	}
	assert(count_prefix("BM,") > 0);
	assert(count_prefix("BS,") > 0);
	assert(count_prefix("BT,") > 0);
#if C_HEIGHT_EST_Z_DIAG
	printf("PASS z diag: BP/BH/BI/BM/B3/BS/BT, raw/pre/post Z, PWM, expiry\n");
#else
	printf("PASS motor diag: BP/BH/BI/BM/BZ/BS/BT, PWM/AZ source, duplicate seq, expiry\n");
#endif
	printf("RESULT OK\n");
	return 0;
}
