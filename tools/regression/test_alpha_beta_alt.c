/*
 * α–β 高度估计器主机回归。
 *
 * 覆盖：32 点静置零点、运动中重开窗口、5 s/100 点固定 AZ 零偏、
 * α/β 正负方向、实际 dt_baro、在线零偏方向与限幅、Ki=0、tau_out=0、
 * 重复/过期样本、过期恢复和 32 位 tick 回绕。
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "AlphaBetaAlt.h"
#include "FlightTuning.h"

#define DT_TICKS 120000u
#define BARO_STEP 6000000u   /* 4 Hz */
#define TICKS_PER_MS (CLOCK_SYS_CLOCK_HZ / 1000u)
#define TICKS_PER_US (CLOCK_SYS_CLOCK_HZ / 1000000u)

static u32 g_now;
static u32 g_seq;

static void imu_step(s32 az_q16, u8 still, u8 att_ready)
{
	AlphaBetaAlt_OnImu(g_now, g_now, DT_TICKS, az_q16, 1, att_ready, still);
	g_now += DT_TICKS;
}

static void baro_step(s32 pressure_01pa, u8 still)
{
	AlphaBetaAlt_OnBaro(g_now, g_now, ++g_seq, pressure_01pa, 1, still);
}

static void get_out(AlphaBetaAltOut *o)
{
	AlphaBetaAlt_Get(g_now, o);
}

static void bring_ready(s32 pressure_01pa, u32 start_tick)
{
	u32 i;

	AlphaBetaAlt_Init();
	g_now = start_tick;
	g_seq = 0;
	for (i = 0; i < 2151; i++) {
		imu_step(0, 1, 1);
		if ((i % 50u) == 0u) baro_step(pressure_01pa, 1);
	}
}

static void test_ready_and_signs(void)
{
	AlphaBetaAltOut o;

	bring_ready(1000000, 1000000u);
	get_out(&o);
	assert(o.zero_ready && o.bias_ready && o.ready && o.hb_valid);
	assert(o.valid);
	assert(abs(o.h_fused_q16) < 200 && abs(o.h_out_q16) < 200);
	assert(abs(o.vz_q16) < 50);

	// 气压比零点高 100 Pa：HB 正向（向下），α、β 修正都应为正。
	for (int i = 0; i < 50; i++) imu_step(0, 1, 1);
	baro_step(1001000, 1);
	get_out(&o);
	assert(o.residual_mm > 0);
	assert(o.h_fused_q16 > 0);
	assert(o.vz_q16 > 0);
#if C_AB_KI_Q16 == 0
	assert(o.b_online_q16 == 0);
#else
	assert(o.b_online_q16 < 0);
#endif

	// 气压比零点低 100 Pa：HB 负向（向上），α、β 修正都应为负。
	bring_ready(1000000, 2000000u);
	for (int i = 0; i < 50; i++) imu_step(0, 1, 1);
	baro_step(999000, 1);
	get_out(&o);
	assert(o.residual_mm < 0);
	assert(o.h_fused_q16 < 0);
	assert(o.vz_q16 < 0);
#if C_AB_KI_Q16 == 0
	assert(o.b_online_q16 == 0);
#else
	assert(o.b_online_q16 > 0);
#endif
}

static void test_dt_baro_and_duplicate(void)
{
	AlphaBetaAltOut o;

	bring_ready(1000000, 3000000u);
	for (int i = 0; i < 51; i++) imu_step(0, 1, 1); /* 255 ms */
	baro_step(1000010, 1);
	get_out(&o);
	assert(o.dt_baro_ticks == 51u * DT_TICKS);

	// 完全相同的时间/序号必须丢弃。
	{
		u32 dup_before;
		u32 seq_before = g_seq;
		u32 tick_before = g_now;
		dup_before = o.duplicate_n;
		AlphaBetaAlt_OnBaro(g_now, tick_before, seq_before, 1000010, 1, 1);
		AlphaBetaAlt_Get(g_now, &o);
		assert(o.duplicate_n == dup_before + 1);
	}
}

static void test_ki_clamp(void)
{
	AlphaBetaAltOut o;
	u32 i;

	bring_ready(1000000, 4000000u);
	for (i = 0; i < 20; i++) {
		imu_step(0, 1, 1);
		baro_step(1002000, 1);
		imu_step(0, 1, 1);
	}
	get_out(&o);
	assert(o.b_online_q16 >= -C_AB_BONLINE_LIMIT_Q16);
	assert(o.b_online_q16 <= C_AB_BONLINE_LIMIT_Q16);
#if C_AB_KI_Q16 == 0
	assert(o.b_online_q16 == 0);
#else
	assert(o.b_online_q16 != 0);
#endif
}

static void test_expire_recover(void)
{
	AlphaBetaAltOut o;
	u32 hold;

	bring_ready(1000000, 5000000u);
	imu_step(0, 1, 1);
	baro_step(1000010, 1);
	get_out(&o);
	hold = g_now;
	g_now += (u32)C_AB_BARO_TIMEOUT_MS * TICKS_PER_MS + 1000u;
	AlphaBetaAlt_Get(g_now, &o);
	assert(o.baro_expired && !o.valid);

	// 恢复：沿用零点，内部/输出高度对齐新 HB，垂速清零。
	baro_step(1001000, 1);
	get_out(&o);
	assert(!o.baro_expired && o.ready && o.hb_valid);
	assert(abs(o.h_fused_q16 - (s32)((1000 * 85 / 10) * 65536 / 1000)) < 300);
	assert(abs(o.h_out_q16 - o.h_fused_q16) < 300);
	assert(abs(o.vz_q16) < 50);
	(void)hold;
}

static void test_zero_reopen_and_wrap(void)
{
	AlphaBetaAltOut o;
	u32 i;
	u32 start = 0xFFFFFFFFu - 3u * BARO_STEP;

	AlphaBetaAlt_Init();
	g_now = start;
	g_seq = 0;
	for (i = 0; i < 5; i++) {
		imu_step(0, 1, 1);
		baro_step(1000000, 1);
	}
	// 未采满 32 点就移动：窗口必须重开。
	imu_step(0, 0, 1);
	for (i = 0; i < 5; i++) {
		imu_step(0, 1, 1);
		baro_step(1000000, 1);
	}
	get_out(&o);
	assert(o.reopen_n > 0);
	assert(!o.zero_ready);

	for (i = 0; i < 2200; i++) {
		imu_step(0, 1, 1);
		if ((i % 50u) == 0u) baro_step(1000000, 1);
	}
	get_out(&o);
	assert(o.zero_ready && o.bias_ready && o.ready);
}

#if C_AB_OUTPUT_TAU_MS == 0
static void test_tau_zero(void)
{
	AlphaBetaAltOut o;

	bring_ready(1000000, 7000000u);
	imu_step(0, 1, 1);
	baro_step(1000100, 1);
	get_out(&o);
	// tau_out=0：一次气压校正后立即读取，输出必须等于融合高度。
	assert(o.h_out_q16 == o.h_fused_q16);
	imu_step(65536, 1, 1);
	get_out(&o);
	assert(abs(o.h_out_q16 - o.h_pred_q16) <= 2);
	assert(o.h_out_q16 == o.h_fused_q16);
}
#endif

static void test_imu_writeback_and_hb_correction(void)
{
	AlphaBetaAltOut before;
	AlphaBetaAltOut after;
	double exp_h;
	double exp_v;

	bring_ready(1000000, 9000000u);
	for (int i = 0; i < 20; i++) imu_step(65536, 1, 1);
	get_out(&before);
	// 20 个 5 ms 拍、恒定 +1 m/s²：Δv≈0.10 m/s，Δh≈0.005 m。
	assert(abs(before.vz_q16 - 6554) <= 20);
	assert(abs(before.h_fused_q16 - 328) <= 20);
	assert(abs(before.h_pred_q16 - before.h_fused_q16) <= 1);

	baro_step(1000000, 1);   // 同一气压高度，HB=0，残差为负
	get_out(&after);
	exp_h = (double)before.h_pred_q16
		+ (double)C_AB_ALPHA_Q16 / 65536.0
		* (0.0 - (double)before.h_pred_q16);
	exp_v = (double)before.v_pred_q16
		+ (double)C_AB_BETA_Q16 / 65536.0
		* (0.0 - (double)before.h_pred_q16)
		/ ((double)after.dt_baro_ticks / (double)CLOCK_SYS_CLOCK_HZ);
	assert(fabs((double)after.h_fused_q16 - exp_h) <= 3.0);
	assert(fabs((double)after.vz_q16 - exp_v) <= 20.0);
}

static void test_float_reference(void)
{
	AlphaBetaAltOut o;
	double x;
	double want;
	double got;
	double exp_vz;
	double exp_h;

	if (C_AB_OUTPUT_TAU_MS == 0) {
		assert(AlphaBetaAlt_TestOutputCoef(DT_TICKS) == 65536u);
	} else {
		x = (double)DT_TICKS
			/ ((double)C_AB_OUTPUT_TAU_MS * (double)TICKS_PER_MS);
		want = 1.0 - exp(-x);
		got = (double)AlphaBetaAlt_TestOutputCoef(DT_TICKS) / 65536.0;
		assert(fabs(got - want) < 2e-5);
	}

	bring_ready(1000000, 8000000u);
	for (int i = 0; i < 50; i++) imu_step(0, 1, 1);
	baro_step(1001000, 1);
	get_out(&o);
	exp_h = (double)C_AB_ALPHA_Q16 / 65536.0
		* ((double)o.residual_mm / 1000.0);
	exp_vz = (double)C_AB_BETA_Q16 / 65536.0
		* ((double)o.residual_mm / 1000.0)
		/ ((double)o.dt_baro_ticks / (double)CLOCK_SYS_CLOCK_HZ);
	assert(fabs((double)o.h_fused_q16 / 65536.0 - exp_h) < 0.01);
	assert(fabs((double)o.vz_q16 / 65536.0 - exp_vz) < 0.01);
}

int main(void)
{
	test_ready_and_signs();
	test_imu_writeback_and_hb_correction();
	test_float_reference();
	test_dt_baro_and_duplicate();
	test_ki_clamp();
	test_expire_recover();
	test_zero_reopen_and_wrap();
#if C_AB_OUTPUT_TAU_MS == 0
	test_tau_zero();
#endif
	printf("PASS alpha-beta alt: zero/bias, alpha/beta signs, dt_baro, "
		   "Ki clamp, expiry/recovery, zero reopen, tick wrap%s\n",
#if C_AB_KI_Q16 == 0
		   ", Ki=0"
#else
		   ""
#endif
	);
#if C_AB_OUTPUT_TAU_MS == 0
	printf("PASS alpha-beta alt: tau_out=0 output follows h_pred\n");
#endif
	printf("RESULT OK\n");
	return 0;
}
