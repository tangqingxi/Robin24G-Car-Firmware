/*
 * 原始气压 UART 诊断回归：真实 BaroRawUart.c + 模拟传感器/时钟/串口。
 *
 * 覆盖：
 *   - 压力通道配置为 4 Hz、8 倍过采样，连续压力测量；
 *   - 未就绪不发帧；读取失败不发帧且不占用序号；
 *   - 成功读样才发 BR1 行，tick 取成功读样时的板端时钟；
 *   - 串口忙丢帧时序号仍递增，主机能看到缺口；
 *   - 负数和零原始压力码原样输出；
 *   - 32 位 tick 回绕后调度仍然正确。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "BaroRawUart.h"
#include "PressSen_Lpc2623.h"

#define PERIOD 6000000u      /* 24 MHz / 4 Hz */
#define POLL   120000u       /* 5 ms */

static u32 now_tick;
static u8 pressure_ready;
static u8 read_failure;
static u8 uart_busy;
static s32 next_raw;
static u8 id_failure;
static u8 configured;
static u32 configured_rate;
static u32 configured_osr;
static u8 continuous_mode;

static char last_line[64];
static unsigned send_calls;
static unsigned sent_ok;

u32 BaroRawUart_TestClock(void)
{
	return now_tick;
}

u8 LPC2623_CheckId(void)
{
	return id_failure;
}

void LPC2623_rateset(u8 sensor, u8 rate, u8 oversampling)
{
	assert(sensor == PRESSURE_SENSOR);
	configured = 1;
	configured_rate = rate;
	configured_osr = oversampling;
}

void LPC2623_start_continuous(u8 mode)
{
	continuous_mode = mode;
}

u8 LPC2623_IsPressureReady(void)
{
	return pressure_ready;
}

u8 LPC2623_ReadRaw(s32 *raw)
{
	if (read_failure) {
		return 1;
	}
	*raw = next_raw;
	return 0;
}

u8 UartTrySend(unsigned char *dat, unsigned char len)
{
	send_calls++;
	if (uart_busy) {
		return 0;
	}
	assert(len < sizeof(last_line));
	memcpy(last_line, dat, len);
	last_line[len] = 0;
	sent_ok++;
	return 1;
}

static void step(u32 tick)
{
	now_tick = tick;
	BaroRawUart_Process();
}

static void reset_case(void)
{
	memset(last_line, 0, sizeof(last_line));
	send_calls = 0;
	sent_ok = 0;
	pressure_ready = 0;
	read_failure = 0;
	uart_busy = 0;
	id_failure = 0;
	configured = 0;
	configured_rate = 0;
	configured_osr = 0;
	continuous_mode = 0;
}

static void expect_line(const char *want, const char *what)
{
	if (strcmp(last_line, want) != 0) {
		printf("FAIL %s: want [%s] got [%s]\n", what, want, last_line);
		assert(0);
	}
}

static void test_config_and_samples(void)
{
	u32 t;
	char want[64];

	reset_case();
	now_tick = 0;
	BaroRawUart_Init();
	step(0);
	assert(configured && configured_rate == 4 && configured_osr == 8);
	assert(continuous_mode == CONTINUOUS_PRESSURE);
	assert(sent_ok == 0);

	/* 未就绪：跳过，不补零。 */
	step(PERIOD);
	assert(sent_ok == 0);

	/* 第一帧：tick 取成功读样时的板端时钟，负值原样输出。 */
	pressure_ready = 1;
	next_raw = -12345;
	t = PERIOD + POLL;
	step(t);
	snprintf(want, sizeof(want), "BR1,%u,1,-12345\n", t);
	expect_line(want, "first negative sample");

	/* 未满一个完整周期：即使就绪也不重复读同一转换。 */
	next_raw = 0;
	step(t + 1000u);
	assert(sent_ok == 1);

	/* 下一周期零值样本。 */
	t += PERIOD;
	step(t);
	snprintf(want, sizeof(want), "BR1,%u,2,0\n", t);
	expect_line(want, "zero sample");

	/* 读取失败：不发帧、不占序号；同周期稍后成功只递增到 3。 */
	read_failure = 1;
	step(t + PERIOD);
	assert(sent_ok == 2);
	read_failure = 0;
	next_raw = 7;
	t += PERIOD + POLL;
	step(t);
	snprintf(want, sizeof(want), "BR1,%u,3,7\n", t);
	expect_line(want, "retry after read failure");

	/* 串口忙：帧丢弃但序号递增，主机看到 3 -> 5 的缺口。 */
	uart_busy = 1;
	next_raw = -1;
	t += PERIOD;
	step(t);
	assert(sent_ok == 3);
	assert(send_calls == 4);
	uart_busy = 0;
	next_raw = 42;
	t += PERIOD;
	step(t);
	snprintf(want, sizeof(want), "BR1,%u,5,42\n", t);
	expect_line(want, "sequence gap after uart busy");
}

static void test_tick_wrap(void)
{
	u32 first = 0xFFFFFF00u;
	u32 second;
	char want[64];

	reset_case();
	pressure_ready = 1;
	BaroRawUart_Init();
	step(first);
	assert(configured && configured_rate == 4 && configured_osr == 8);

	next_raw = 5;
	step(first + 16u);
	snprintf(want, sizeof(want), "BR1,%u,1,5\n", first + 16u);
	expect_line(want, "sample before tick wrap");

	/* 下一次调度时间越过 2^32，自然回绕到小 tick。 */
	second = (first + 16u) + PERIOD;
	next_raw = 6;
	step(second);
	snprintf(want, sizeof(want), "BR1,%u,2,6\n", second);
	expect_line(want, "sample after tick wrap");
	assert(second < first);
	assert(sent_ok == 2);
}

int main(void)
{
	test_config_and_samples();
	test_tick_wrap();
	printf("PASS baro raw uart: config 4Hz/OSR8, new sample only, "
		   "failure skip, seq gap, negative/zero, tick wrap\n");
	printf("RESULT OK\n");
	return 0;
}
