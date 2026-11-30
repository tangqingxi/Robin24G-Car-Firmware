#include <stdio.h>
#include <stdlib.h>
#include "TwoStage.h"
#include "K3Baro.h"

#define Q16 65536
#define AZ_STEP 120000u
#define HB_STEP 6000000u

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #expr); \
		exit(1); \
	} \
} while (0)

static void reset(void)
{
	K3Baro_Init();
	TwoStage_Init();
}

static void hb(s32 mm, u32 seq, u32 tick)
{
	K3Baro_Add(mm, tick, seq);
	TwoStage_Hb(mm * Q16 / 1000, seq, tick);
}

static void prediction_and_stats(void)
{
	u32 t = 1000000u;
	reset();
	hb(0, 1u, t);
	TwoStage_Az(-100 * Q16, t, 190, 1);
	TwoStage_Az(100 * Q16, t + AZ_STEP, 190, 1);
	CHECK(g_two_stage.vz_q16 == -Q16 / 2 && g_two_stage.h_q16 == -81);
	TwoStage_Az(0, t + 2u * AZ_STEP, 190, 1);
	CHECK(g_two_stage.vz_q16 == 0 && g_two_stage.h_q16 == -162);
	CHECK(g_two_stage.n == 3u && g_two_stage.over04 == 1u);
	CHECK(g_two_stage.peak_vz_q16 == Q16 / 2);
	CHECK(g_two_stage.motor_on && g_two_stage.base_pwm == 190u);
	TwoStage_Az(0, t + 2u * AZ_STEP, 190, 1);
	CHECK(g_two_stage.n == 3u && g_two_stage.gap_count == 0u);
}

static void hb_between_az_and_wrap(void)
{
	u32 t = 0xffff0000u;
	reset();
	TwoStage_Az(100 * Q16, t, 60, 1);
	hb(0, 1u, t);
	CHECK(g_two_stage.gap_count == 0u && !g_two_stage.valid && !g_two_stage.hb_count);
	hb(0, 2u, t + AZ_STEP / 2u);
	CHECK(g_two_stage.valid && g_two_stage.hb_valid && g_two_stage.hb_count == 1u);
	CHECK(g_two_stage.h_pred_q16 == 20 && g_two_stage.vz_pred_q16 == 16384);
	CHECK(g_two_stage.h_q16 == 1 && g_two_stage.vz_q16 == 819);
	TwoStage_Az(0, t + AZ_STEP, 60, 1);
	CHECK(g_two_stage.h_q16 == 23 && g_two_stage.vz_q16 == 17203);
	CHECK(g_two_stage.tick == t + AZ_STEP && g_two_stage.gap_count == 0u);
	// 迟到样本的采样时刻在回绕前，发布时刻已经回绕。
	hb(0, 3u, t + 64000u);
	CHECK(g_two_stage.tick == t + AZ_STEP && g_two_stage.late_hb == 1u);
	CHECK(g_two_stage.h_pred_q16 == 23 && g_two_stage.vz_pred_q16 == 17203);
	CHECK(g_two_stage.hb_count == 2u && g_two_stage.vz_q16 == 860);
	hb(0, 3u, t + 64000u);
	CHECK(g_two_stage.duplicate == 1u && g_two_stage.hb_count == 2u);
	CHECK(g_two_stage.tick == t + AZ_STEP && g_two_stage.late_hb == 1u);
	TwoStage_Az(0, t + 2u * AZ_STEP, 60, 1);
	CHECK(g_two_stage.vz_q16 == 860 && g_two_stage.gap_count == 0u);
}

static void az_gap(void)
{
	u32 t = 1000000u;
	reset();
	TwoStage_Az(Q16, t, 0, 0);
	hb(0, 1u, t);
	TwoStage_Az(Q16, t + 2400000u, 0, 0);
	CHECK(g_two_stage.vz_q16 == 6553 && !g_two_stage.gap_count);
	TwoStage_Az(0, t + 4800001u, 0, 0);
	CHECK(g_two_stage.vz_q16 == 6553 && g_two_stage.gap_count == 1u);
}

static void expiry_and_recovery(int poll_az)
{
	u32 t = 1000000u;
	u32 expired = t + HB_STEP + K3_BARO_MAX_AGE_TICKS + 1u;
	reset();
	hb(1000, 1u, t);
	hb(1060, 2u, t + HB_STEP);
	CHECK(g_two_stage.valid && g_two_stage.vz_q16 > 0);
	if (poll_az) {
		TwoStage_Az(0, expired - 1u, 0, 0);
		CHECK(g_two_stage.valid && g_two_stage.expired_count == 0u);
		TwoStage_Az(0, expired, 0, 0);
		CHECK(!g_two_stage.valid && !g_two_stage.hb_valid && !g_two_stage.vz_q16);
		CHECK(g_two_stage.expired_count == 1u);
	}
	hb(3000, 3u, expired + AZ_STEP);
	CHECK(!g_two_stage.valid && !g_two_stage.hb_valid && !g_two_stage.vz_q16);
	CHECK(g_two_stage.h_q16 == 3 * Q16 && g_two_stage.hb_count == 1u);
	CHECK(g_two_stage.expired_count == 1u);
	hb(2940, 4u, expired + AZ_STEP + HB_STEP);
	CHECK(g_two_stage.valid && g_two_stage.hb_valid && g_two_stage.hb_count == 2u);
	CHECK(g_two_stage.vz_q16 == -14942 && g_two_stage.h_q16 == 192872);
}

int main(void)
{
	prediction_and_stats();
	hb_between_az_and_wrap();
	az_gap();
	expiry_and_recovery(0);
	expiry_and_recovery(1);
	puts("PASS TwoStage: AZ, HB correction, counters, gap, late, duplicate, expiry, wrap");
	return 0;
}
