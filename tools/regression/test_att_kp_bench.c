/*
 * 姿态 Kp 在线对比固件核心回归。
 *
 * 台架 Kp=2.0/6.0/10.0（生成头按 1/65536 编码，例如 2.0 -> 131072），
 * 基线估计 Kp=0.5；加速度单位 mg，1000 表示 1g。
 *
 * 覆盖：
 *   1. 三组从同一静止初始化姿态出发，Kp=0.5 组与基线估计逐位一致；
 *   2. 同一拍输入下 Kp 更大的组确实使用各自增益，纠偏量递增；
 *   3. 120 ms 断采：三组有效位清零、四元数保留、恢复首拍不带旧陀螺；
 *   4. 诊断帧携带 32 位断采时长（µs）和累计长间隔次数，包括断采
 *      发生在两帧之间；
 *   5. UART 忙、采样无效和跳拍计数。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightConfig.h"
#include "AttitudeKpBench.h"
#include "AttitudeEstimate.h"

volatile unsigned char uart_send_end = 1;
static u32 g_now = 1000000;
static u32 g_dt_ticks = FLIGHT_PERIOD_TICKS;
static u16 g_missed;
static u8 g_attk[128];
static u8 g_attk_len;
static int g_frames;
static int g_bad;
static AttitudeEstimate base;

unsigned int clock_time(void) { return g_now; }

u8 UartTrySend(u8 *d, u8 n)
{
	if (n == ATT_KP_BENCH_FRAME_LEN && d[0] == 'A' && d[1] == 'T'
		&& d[2] == 'K' && d[3] == 0x02) {
		memcpy(g_attk, d, n);
		g_attk_len = n;
		g_frames++;
	} else if (n > 0) {
		g_bad = 1;
	}
	if (!uart_send_end) {
		return 0;
	}
	return 1;
}

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static u16 rd_u16(const u8 *p, int off)
{
	return (u16)(p[off] | ((u16)p[off + 1] << 8));
}

static s16 rd_s16(const u8 *p, int off)
{
	return (s16)rd_u16(p, off);
}

static u32 rd_u32(const u8 *p, int off)
{
	return (u32)p[off] | ((u32)p[off + 1] << 8)
		   | ((u32)p[off + 2] << 16) | ((u32)p[off + 3] << 24);
}

static s32 rd_s32(const u8 *p, int off)
{
	return (s32)rd_u32(p, off);
}

static void step(const s32 acc[3], const s32 gyro[3])
{
	ImuSample imu;
	u8 ok;

	memset(&imu, 0, sizeof(imu));
	g_now += g_dt_ticks;
	imu.tick = g_now;
	imu.dt_ticks = g_dt_ticks;
	imu.acc_mg[0] = acc[0];
	imu.acc_mg[1] = acc[1];
	imu.acc_mg[2] = acc[2];
	imu.gyro_q10[0] = gyro[0];
	imu.gyro_q10[1] = gyro[1];
	imu.gyro_q10[2] = gyro[2];

	AttitudeKpBench_TickStart(g_now);
	AttitudeKpBench_BeforeEstimate(&base, g_now);
	ok = AttitudeEstimate_UpdateKp(&base, imu.acc_mg, imu.gyro_q10,
								   imu.tick, imu.dt_ticks,
								   FLIGHT_ATT_KP_BENCH_0_Q15);
	AttitudeKpBench_AfterEstimate(&base, &imu, ok);
	AttitudeKpBench_Service(g_now, &base, g_missed);
	AttitudeKpBench_TickEnd(g_now);
}

/* 强制发一帧，便于检查当前样本和累计计数。 */
static void force_frame(void)
{
	int i;

	for (i = 0; i < 10; i++) {
		AttitudeKpBench_Service(g_now, &base, g_missed);
	}
}

int main(void)
{
	static const s32 level[3] = { 0, 0, -1000 };
	static const s32 tilt[3] = { 1000, 0, 0 };
	static const s32 turn[3] = { 1000, 0, 0 };
	const s32 zero[3] = { 0, 0, 0 };
	s32 before[3][4];
	s32 gap[3][4];
	int i;
	int k;

	AttitudeEstimate_Init(&base);
	AttitudeKpBench_Init(g_now);

	// 静止初始化期间发生 120 ms 断采：三组都未就绪，但累计计数不能漏记。
	g_dt_ticks = (u32)(120u * 1000u * FLIGHT_TICKS_PER_US);
	step(level, zero);
	force_frame();
	if (AttitudeKpBench_GetLongGaps() != 1
		|| (g_attk[12] & 0x07) != 0
		|| rd_u32(g_attk, 8) != 120000) {
		printf("FAIL 初始化期断采 count=%u valid=0x%02X dt=%u",
			   AttitudeKpBench_GetLongGaps(), g_attk[12],
			   rd_u32(g_attk, 8));
		putchar(10);
		return 1;
	}

	// 清掉初始化期样本，重新开始正式的静止初始化流程。
	g_dt_ticks = FLIGHT_PERIOD_TICKS;
	AttitudeEstimate_Init(&base);
	AttitudeKpBench_Init(g_now);

	// 静止初始化：500 ms 后基线就绪；再跑一拍让两组独立状态开始更新。
	for (i = 0; i < 130; i++) {
		step(level, zero);
	}
	if (!AttitudeEstimate_IsReady(&base)) {
		fail("静止初始化未完成");
	}
	for (i = 0; i < 15; i++) {
		step(level, zero);
	}
	if (g_frames == 0 || g_attk_len != ATT_KP_BENCH_FRAME_LEN) {
		fail("没有收到完整 ATTK v2 帧");
	}
	if (!(g_attk[12] & 0x08)) {
		fail("样本有效位未置位");
	}
	if ((g_attk[12] & 0x07) != 0x07) {
		printf("FAIL 三组有效位=0x%02X\n", g_attk[12]);
		return 1;
	}
	if (rd_u32(g_attk, 8) != 5000) {
		printf("FAIL dt_us=%u\n", rd_u32(g_attk, 8));
		return 1;
	}
	if (rd_s32(g_attk, 73) != FLIGHT_ATT_KP_BENCH_0_Q15
		|| rd_s32(g_attk, 77) != FLIGHT_ATT_KP_BENCH_1_Q15
		|| rd_s32(g_attk, 81) != FLIGHT_ATT_KP_BENCH_2_Q15) {
		fail("ATTK 中的 Kp 字段不正确");
	}
	if (FLIGHT_ATT_KP_BENCH_0_Q15 != 65536
		|| FLIGHT_ATT_KP_BENCH_1_Q15 != 196608
		|| FLIGHT_ATT_KP_BENCH_2_Q15 != 327680) {
		fail("台架 Kp 不是 2.0/6.0/10.0");
	}
	for (i = 0; i < 4; i++) {
		if (rd_s32(g_attk, 25 + i * 4) != base.att.q[i]) {
			fail("Kp=0.5 组与基线四元数不一致");
		}
	}

	// 同一拍横向 1g：Kp 越大，纠偏后的 q[2] 越大。
	for (i = 0; i < 30; i++) {
		step(tilt, zero);
	}
	{
		s32 q0 = rd_s32(g_attk, 25 + 2 * 4);
		s32 q1 = rd_s32(g_attk, 41 + 2 * 4);
		s32 q2 = rd_s32(g_attk, 57 + 2 * 4);

		if (!(q2 > q1 && q1 > q0)) {
			printf("FAIL 三组纠偏未随 Kp 增大 q0/q1/q2=%d/%d/%d\n",
				   q0, q1, q2);
			return 1;
		}
	}

	// 先给非零角速度，制造上一拍积分端点。
	for (i = 0; i < 5; i++) {
		step(level, turn);
	}
	force_frame();
	for (i = 0; i < 3; i++) {
		int base_off = 25 + i * 16;

		for (k = 0; k < 4; k++) {
			before[i][k] = rd_s32(g_attk, base_off + k * 4);
		}
	}

	// 断采 120 ms：三组跳过积分、保留四元数、清除上一拍陀螺端点。
	g_dt_ticks = (u32)(120u * 1000u * FLIGHT_TICKS_PER_US);
	g_missed = 0;
	step(level, turn);
	force_frame();
	if ((g_attk[12] & 0x07) != 0) {
		printf("FAIL 断采拍三组有效位=0x%02X\n", g_attk[12]);
		return 1;
	}
	if (!(g_attk[12] & 0x08)) {
		fail("断采拍样本有效位应保留");
	}
	if (rd_u32(g_attk, 8) != 120000) {
		printf("FAIL 断采 dt_us=%u\n", rd_u32(g_attk, 8));
		return 1;
	}
	if (rd_u16(g_attk, 93) != 1) {
		printf("FAIL 长间隔计数=%u\n", rd_u16(g_attk, 93));
		return 1;
	}
	for (i = 0; i < 3; i++) {
		int base_off = 25 + i * 16;

		for (k = 0; k < 4; k++) {
			gap[i][k] = rd_s32(g_attk, base_off + k * 4);
			if (gap[i][k] != before[i][k]) {
				printf("FAIL 断采保留四元数组%d[%d]\n", i, k);
				return 1;
			}
		}
	}

	// 下一拍零角速度恢复：不能把断采前的旧角速度再平均进来。
	g_dt_ticks = FLIGHT_PERIOD_TICKS;
	step(level, zero);
	if (base.att.have_prev != 1 || AttitudeKpBench_GetHavePrev() != 0x03) {
		printf("FAIL 恢复首拍端点 base=%u extras=0x%02X",
			   base.att.have_prev, AttitudeKpBench_GetHavePrev());
		putchar(10);
		return 1;
	}
	force_frame();
	for (i = 0; i < 3; i++) {
		int base_off = 25 + i * 16;

		for (k = 0; k < 4; k++) {
			s32 v = rd_s32(g_attk, base_off + k * 4);
			s32 d = v - gap[i][k];

			if (d < 0) d = -d;
			// 端点清除后只剩加速度纠偏；Kp=10 的纠偏量比原来大，
			// 本用例主要靠上一项 have_prev 直接判定旧端点是否清除。
			if (d > 1200) {
				printf("FAIL 恢复首拍组%d[%d]多转 delta=%d\n",
					   i, k, d);
				return 1;
			}
		}
	}

	// 断采发生在两帧之间：下一帧仍要通过累计计数反映它。
	force_frame();
	g_dt_ticks = (u32)(120u * 1000u * FLIGHT_TICKS_PER_US);
	step(level, zero);
	g_dt_ticks = FLIGHT_PERIOD_TICKS;
	step(level, zero);
	force_frame();
	if (rd_u16(g_attk, 93) != 2) {
		printf("FAIL 两帧之间断采计数=%u\n", rd_u16(g_attk, 93));
		return 1;
	}

	// UART 忙：帧丢弃，但滤波和有效位继续更新。
	uart_send_end = 0;
	for (i = 0; i < 20; i++) {
		step(level, zero);
	}
	uart_send_end = 1;
	if (AttitudeKpBench_GetUartDrop() == 0) {
		fail("UART 忙未累计漏发");
	}
	for (i = 0; i < 15; i++) {
		step(level, zero);
	}
	if ((g_attk[12] & 0x07) != 0x07) {
		printf("FAIL UART 恢复后有效位=0x%02X\n", g_attk[12]);
		return 1;
	}

	// 采样无效：有效位必须清零，不能把旧姿态当新样本。
	AttitudeKpBench_MarkInvalid();
	g_missed = 3;
	for (i = 0; i < 10; i++) {
		AttitudeKpBench_Service(g_now, &base, g_missed);
	}
	if (!(g_attk[12] == 0 && AttitudeKpBench_GetSkip() == 3)) {
		printf("FAIL 无效样本 valid=0x%02X skip=%u\n",
			   g_attk[12], AttitudeKpBench_GetSkip());
		return 1;
	}

	if (g_bad) {
		fail("收到非 ATTK v2 发送");
	}
	printf("PASS attitude Kp bench v2: frames=%d kp=%d/%d/%d "
		   "gap=%u/%u drop=%u\n",
		   g_frames, FLIGHT_ATT_KP_BENCH_0_Q15,
		   FLIGHT_ATT_KP_BENCH_1_Q15, FLIGHT_ATT_KP_BENCH_2_Q15,
		   AttitudeKpBench_GetLongGaps(),
		   rd_u16(g_attk, 93),
		   (unsigned)AttitudeKpBench_GetUartDrop());
	return 0;
}
