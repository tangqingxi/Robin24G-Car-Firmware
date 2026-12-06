/*
 * 原始气压 / 定点温补逐样本对照回归：真实 BaroCompUart.c + BaroFixed.c，
 * 模拟传感器、时钟和串口。
 *
 * 覆盖：
 *   - 压力 4 Hz / OSR8、温度 1 Hz / OSR1、连续压力+温度；
 *   - 每个压力样本一行 BC1，含 tick、seq、原始码、温度及其 tick、温补值、有效位；
 *   - 首次温度未到、温度读取失败、温度过期、温度原始值为 0、校准无效；
 *   - 压力未就绪/读取失败不发帧；串口忙丢帧但序号递增；
 *   - 32 位 tick 回绕。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "BaroCompUart.h"
#include "BaroFixed.h"
#include "PressSen_Lpc2623.h"

#define PERIOD 6000000u      /* 24 MHz / 4 Hz */
#define POLL   120000u       /* 5 ms */

static u32 now_tick;
static u8 ready_bits;
static u8 temp_fail;
static u8 pressure_fail;
static u8 cal_fail;
static u8 uart_busy;
static s32 temp_value;
static s32 pressure_value;
static u8 pressure_rate;
static u8 pressure_osr;
static u8 temp_rate;
static u8 temp_osr;
static u8 start_mode;
static unsigned sent_ok;

static char last_line[128];

/* 与 test_baro_fixed.c 相同的合成系数：C00=-1、C10=1，其余为 0。 */
static const u8 cal_block[LPC2623_CALIB_BYTES] = {
	0, 0, 0, 0, 0, 0,
	0xFF, 0xFF, 0xF0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0
};

static BaroFixedCal_t test_cal;

u32 BaroCompUart_TestClock(void)
{
	return now_tick;
}

u8 LPC2623_CheckId(void)
{
	return 0;
}

void LPC2623_rateset(u8 sensor, u8 rate, u8 oversampling)
{
	if (sensor == PRESSURE_SENSOR) {
		pressure_rate = rate;
		pressure_osr = oversampling;
	} else if (sensor == TEMPERATURE_SENSOR) {
		temp_rate = rate;
		temp_osr = oversampling;
	}
}

void LPC2623_start_continuous(u8 mode)
{
	start_mode = mode;
}

u8 LPC2623_ReadReady(u8 *bits)
{
	*bits = ready_bits;
	return 0;
}

u8 LPC2623_ReadTempRaw(s32 *raw)
{
	if (temp_fail) {
		return 1;
	}
	*raw = temp_value;
	return 0;
}

u8 LPC2623_ReadRaw(s32 *raw)
{
	if (pressure_fail) {
		return 1;
	}
	*raw = pressure_value;
	return 0;
}

u8 LPC2623_ReadCalibration(u8 block[LPC2623_CALIB_BYTES], u8 *cfg)
{
	if (cal_fail) {
		return 1;
	}
	memcpy(block, cal_block, LPC2623_CALIB_BYTES);
	*cfg = 0x23;                         /* 4 Hz / OSR8 */
	return 0;
}

u8 UartTrySend(unsigned char *dat, unsigned char len)
{
	if (uart_busy) {
		return 0;
	}
	assert(len < sizeof(last_line));
	memcpy(last_line, dat, len);
	last_line[len] = 0;
	sent_ok++;
	return 1;
}

static void reset_case(void)
{
	memset(last_line, 0, sizeof(last_line));
	now_tick = 0;
	ready_bits = 0;
	temp_fail = 0;
	pressure_fail = 0;
	cal_fail = 0;
	uart_busy = 0;
	temp_value = 93000;
	pressure_value = 1390000;
	pressure_rate = 0;
	pressure_osr = 0;
	temp_rate = 0;
	temp_osr = 0;
	start_mode = 0;
	sent_ok = 0;
	assert(BaroFixed_LoadCalibrationBlock(cal_block, 0x23, &test_cal) == 0);
}

static void step(u32 tick)
{
	now_tick = tick;
	BaroCompUart_Process();
}

static s32 expect_comp(s32 raw, s32 temp)
{
	s32 out = 0;

	assert(BaroFixed_Compensate01Pa(raw, temp, &test_cal, &out)
		   == BARO_FIXED_OK);
	return out;
}

static void expect_exact(const char *want, const char *what)
{
	if (strcmp(last_line, want) != 0) {
		printf("FAIL %s:\n want [%s]\n got  [%s]\n", what, want, last_line);
		assert(0);
	}
}

int main(void)
{
	char want[128];
	u32 t;
	s32 comp;

	reset_case();
	BaroCompUart_Init();
	step(0);
	assert(pressure_rate == 4 && pressure_osr == 8);
	assert(temp_rate == 1 && temp_osr == 1);
	assert(start_mode == CONTINUOUS_P_AND_T);
	assert(sent_ok == 0);

	/* 首次只有压力：温度字段和温补字段都为空。 */
	ready_bits = LPC2623_PRESSURE_READY;
	t = PERIOD + POLL;
	step(t);
	snprintf(want, sizeof(want), "BC1,%u,1,1390000,,,,0\n", t);
	expect_exact(want, "first pressure without temperature");

	/* 温度与压力同时就绪：先读温度，再用它温补本样本。 */
	t += PERIOD;
	ready_bits = LPC2623_PRESSURE_READY | LPC2623_TEMP_READY;
	comp = expect_comp(1390000, 93000);
	step(t);
	snprintf(want, sizeof(want), "BC1,%u,2,1390000,93000,%u,%d,1\n",
			 t, t, comp);
	expect_exact(want, "temperature and pressure together");

	/* 温度读取失败：保留上一条有效温度，仍在其时效内。 */
	t += PERIOD;
	ready_bits = LPC2623_PRESSURE_READY | LPC2623_TEMP_READY;
	temp_fail = 1;
	pressure_value = 1390100;
	comp = expect_comp(1390100, 93000);
	step(t);
	snprintf(want, sizeof(want), "BC1,%u,3,1390100,93000,%u,%d,1\n",
			 t, t - PERIOD, comp);
	expect_exact(want, "temperature read failure keeps last valid");

	/* 只读到温度：更新温度 tick，但不发帧；下一压力样本使用它。 */
	temp_fail = 0;
	t += PERIOD;
	ready_bits = LPC2623_TEMP_READY;
	temp_value = 93100;
	step(t);
	assert(sent_ok == 3);
	t += POLL;
	ready_bits = LPC2623_PRESSURE_READY;
	pressure_value = 1390200;
	comp = expect_comp(1390200, 93100);
	step(t);
	snprintf(want, sizeof(want), "BC1,%u,4,1390200,93100,%u,%d,1\n",
			 t, t - POLL, comp);
	expect_exact(want, "temperature-only update used by next pressure");

	/* 温度超过 2.5 s 未更新：原始压力照发，温补字段留空。 */
	t = 90000000u;
	ready_bits = LPC2623_PRESSURE_READY;
	pressure_value = 1390300;
	step(t);
	snprintf(want, sizeof(want), "BC1,%u,5,1390300,93100,%u,,0\n",
			 t, 24120000u);
	expect_exact(want, "expired temperature leaves comp blank");

	/* 新温度到达后恢复温补。 */
	t += PERIOD;
	ready_bits = LPC2623_PRESSURE_READY | LPC2623_TEMP_READY;
	temp_value = 93200;
	pressure_value = 1390400;
	comp = expect_comp(1390400, 93200);
	step(t);
	snprintf(want, sizeof(want), "BC1,%u,6,1390400,93200,%u,%d,1\n",
			 t, t, comp);
	expect_exact(want, "new temperature restores compensation");

	/* 压力读取失败：不发帧、不占序号；同周期稍后成功只递增 1。 */
	t += PERIOD;
	ready_bits = LPC2623_PRESSURE_READY;
	pressure_fail = 1;
	step(t);
	assert(sent_ok == 6);
	pressure_fail = 0;
	pressure_value = 1390500;
	t += POLL;
	comp = expect_comp(1390500, 93200);
	step(t);
	snprintf(want, sizeof(want), "BC1,%u,7,1390500,93200,%u,%d,1\n",
			 t, 96000000u, comp);
	expect_exact(want, "pressure retry after read failure");

	/* 串口忙：帧丢弃但序号递增，下一帧出现 7 -> 9 缺口。 */
	t += PERIOD;
	ready_bits = LPC2623_PRESSURE_READY;
	pressure_value = 1390600;
	uart_busy = 1;
	step(t);
	assert(sent_ok == 7);
	uart_busy = 0;
	pressure_value = 1390700;
	t += PERIOD;
	comp = expect_comp(1390700, 93200);
	step(t);
	snprintf(want, sizeof(want), "BC1,%u,9,1390700,93200,%u,%d,1\n",
			 t, 96000000u, comp);
	expect_exact(want, "sequence gap after uart busy");

	/* 温度原始值为 0：原始压力照发，温补失败留空。 */
	t += PERIOD;
	ready_bits = LPC2623_PRESSURE_READY | LPC2623_TEMP_READY;
	temp_value = 0;
	pressure_value = 1390800;
	step(t);
	snprintf(want, sizeof(want), "BC1,%u,10,1390800,0,%u,,0\n", t, t);
	expect_exact(want, "zero temperature leaves comp blank");

	/* 校准读取失败：温度正常，但温补字段留空。 */
	reset_case();
	cal_fail = 1;
	BaroCompUart_Init();
	step(0);
	ready_bits = LPC2623_PRESSURE_READY | LPC2623_TEMP_READY;
	t = PERIOD + POLL;
	step(t);
	snprintf(want, sizeof(want), "BC1,%u,1,1390000,93000,%u,,0\n", t, t);
	expect_exact(want, "bad calibration leaves comp blank");

	/* 32 位 tick 回绕：温度 tick 跨过 2^32 后时效仍按无符号差计算。 */
	reset_case();
	BaroCompUart_Init();
	now_tick = 0xFFFFFF00u;
	BaroCompUart_Process();              /* 配置 */
	ready_bits = LPC2623_PRESSURE_READY | LPC2623_TEMP_READY;
	step(0xFFFFFF00u);
	snprintf(want, sizeof(want), "BC1,4294967040,1,1390000,93000,4294967040,%d,1\n",
			 expect_comp(1390000, 93000));
	expect_exact(want, "sample before tick wrap");

	ready_bits = LPC2623_PRESSURE_READY;
	pressure_value = 1390100;
	step(5999744u);                      /* 0xFFFFFF00 + 6,000,000 回绕后 */
	snprintf(want, sizeof(want), "BC1,5999744,2,1390100,93000,4294967040,%d,1\n",
			 expect_comp(1390100, 93000));
	expect_exact(want, "sample after tick wrap");

	printf("PASS baro comp uart: 4Hz/OSR8 pressure, 1Hz/OSR1 temp, "
		   "per-sample fixed compensation, stale/invalid blank, seq gap, tick wrap\n");
	printf("RESULT OK\n");
	return 0;
}
