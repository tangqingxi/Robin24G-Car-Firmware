/*
 * 姿态 Kp 在线对比固件核心回归。
 *
 * 覆盖：
 *   1. 三组从同一静止初始化姿态出发，Kp=0.5 组与基线估计逐位一致；
 *   2. 同一拍输入下 Kp=1.0/2.0 组确实使用各自增益；
 *   3. 20 Hz ATTK 帧包含三组四元数、Kp、加速度、陀螺、tick、dt 和有效位；
 *   4. UART 忙、采样无效和跳拍计数行为。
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
static u8 g_attk[128];
static u8 g_attk_len;
static int g_frames;
static int g_bad;
static AttitudeEstimate base;

unsigned int clock_time(void) { return g_now; }

u8 UartTrySend(u8 *d, u8 n)
{
	if (n == ATT_KP_BENCH_FRAME_LEN && d[0] == 'A' && d[1] == 'T'
		&& d[2] == 'K' && d[3] == 0x01) {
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

static void step(const s32 acc[3], const s32 gyro[3], u16 missed)
{
	ImuSample imu;
	u8 ok;

	memset(&imu, 0, sizeof(imu));
	g_now += FLIGHT_PERIOD_TICKS;
	imu.tick = g_now;
	imu.dt_ticks = FLIGHT_PERIOD_TICKS;
	imu.acc_mg[0] = acc[0];
	imu.acc_mg[1] = acc[1];
	imu.acc_mg[2] = acc[2];
	imu.gyro_q10[0] = gyro[0];
	imu.gyro_q10[1] = gyro[1];
	imu.gyro_q10[2] = gyro[2];

	AttitudeKpBench_TickStart(g_now);
	AttitudeKpBench_BeforeEstimate(&base, g_now);
	ok = AttitudeEstimate_Update(&base, imu.acc_mg, imu.gyro_q10,
								 imu.tick, imu.dt_ticks);
	AttitudeKpBench_AfterEstimate(&base, &imu, ok);
	AttitudeKpBench_Service(g_now, &base, missed);
	AttitudeKpBench_TickEnd(g_now);
}

int main(void)
{
	static const s32 level[3] = { 0, 0, -1000 };
	static const s32 tilt[3] = { 1000, 0, 0 };
	const s32 zero[3] = { 0, 0, 0 };
	int i;

	AttitudeEstimate_Init(&base);
	AttitudeKpBench_Init(g_now);

	// 静止初始化：500 ms 后基线就绪；再跑一拍让两组独立状态开始更新。
	for (i = 0; i < 130; i++) {
		step(level, zero, 0);
	}
	if (!AttitudeEstimate_IsReady(&base)) {
		fail("静止初始化未完成");
	}
	for (i = 0; i < 15; i++) {
		step(level, zero, 0);
	}
	if (g_frames == 0 || g_attk_len != ATT_KP_BENCH_FRAME_LEN) {
		fail("没有收到完整 ATTK 帧");
	}
	if (!(g_attk[10] & 0x08)) {
		fail("样本有效位未置位");
	}
	if ((g_attk[10] & 0x07) != 0x07) {
		printf("FAIL 三组有效位=0x%02X\n", g_attk[10]);
		return 1;
	}
	if (rd_s32(g_attk, 71) != FLIGHT_ATT_KP_BENCH_0_Q15
		|| rd_s32(g_attk, 75) != FLIGHT_ATT_KP_BENCH_1_Q15
		|| rd_s32(g_attk, 79) != FLIGHT_ATT_KP_BENCH_2_Q15) {
		fail("ATTK 中的 Kp 字段不正确");
	}
	if (rd_u16(g_attk, 8) != 5000) {
		printf("FAIL dt_us=%u\n", rd_u16(g_attk, 8));
		return 1;
	}
	for (i = 0; i < 4; i++) {
		if (rd_s32(g_attk, 23 + i * 4) != base.att.q[i]) {
			fail("Kp=0.5 组与基线四元数不一致");
		}
	}

	// 同一拍横向 1g：Kp 越大，纠偏后的 q[2] 越大。
	for (i = 0; i < 30; i++) {
		step(tilt, zero, 0);
	}
	{
		s32 q0 = rd_s32(g_attk, 23 + 2 * 4);
		s32 q1 = rd_s32(g_attk, 39 + 2 * 4);
		s32 q2 = rd_s32(g_attk, 55 + 2 * 4);

		if (!(q2 > q1 && q1 > q0)) {
			printf("FAIL 三组纠偏未随 Kp 增大 q0/q1/q2=%d/%d/%d\n",
				   q0, q1, q2);
			return 1;
		}
	}

	// UART 忙：帧丢弃，但滤波和有效位继续更新。
	uart_send_end = 0;
	for (i = 0; i < 20; i++) {
		step(level, zero, 0);
	}
	uart_send_end = 1;
	if (AttitudeKpBench_GetUartDrop() == 0) {
		fail("UART 忙未累计漏发");
	}
	for (i = 0; i < 15; i++) {
		step(level, zero, 0);
	}
	if (g_attk[10] != 0x0F) {
		printf("FAIL UART 恢复后有效位=0x%02X\n", g_attk[10]);
		return 1;
	}

	// 采样无效：有效位必须清零，不能把旧姿态当新样本。
	AttitudeKpBench_MarkInvalid();
	for (i = 0; i < 10; i++) {
		AttitudeKpBench_Service(g_now, &base, 3);
	}
	if (!(g_attk[10] == 0 && AttitudeKpBench_GetSkip() == 3)) {
		printf("FAIL 无效样本 valid=0x%02X skip=%u\n",
			   g_attk[10], AttitudeKpBench_GetSkip());
		return 1;
	}

	if (g_bad) {
		fail("收到非 ATTK 发送");
	}
	printf("PASS attitude Kp bench: frames=%d kp=%d/%d/%d "
		   "skip=%u drop=%u\n",
		   g_frames, FLIGHT_ATT_KP_BENCH_0_Q15,
		   FLIGHT_ATT_KP_BENCH_1_Q15, FLIGHT_ATT_KP_BENCH_2_Q15,
		   AttitudeKpBench_GetSkip(),
		   (unsigned)AttitudeKpBench_GetUartDrop());
	return 0;
}
