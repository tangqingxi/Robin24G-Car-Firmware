/*
 * 气压采样率与时序统计回归。
 * 配置速率单位 Hz，过采样为倍数；服务时间的输入为系统 tick（24 MHz），
 * 阶段耗时和剩余预算单位为 µs。覆盖压力/温度配置、重试、延后、
 * 重试耗尽、阶段号和统计计数，防止把普通等待误计为延后。
 */
#include <stdio.h>
#include "BaroMeasure.h"
#include "BaroFixed.h"
#include "PressSen_Lpc2623.h"

static int p_rate, p_over, t_rate, t_over;
static int start_mode;
static int ready_ret;
static u8 ready_bits;

u8 LPC2623_CheckId(void) { return 0; }
void LPC2623_rateset(uint8_t sensor, uint8_t rate, uint8_t over)
{
	if (sensor == PRESSURE_SENSOR) { p_rate = rate; p_over = over; }
	if (sensor == TEMPERATURE_SENSOR) { t_rate = rate; t_over = over; }
}
void LPC2623_start_continuous(u8 mode) { start_mode = mode; }
u8 LPC2623_ReadReady(u8 *bits)
{
	if (bits) *bits = ready_bits;
	return (u8)ready_ret;
}
u8 LPC2623_ReadRaw(s32 *raw) { if (raw) *raw = 0; return 0; }
u8 LPC2623_ReadTempRaw(s32 *raw) { if (raw) *raw = 0; return 0; }
u8 LPC2623_ReadCalibration(u8 *block, u8 *cfg) { (void)block; (void)cfg; return 0; }
u8 BaroFixed_LoadCalibration(BaroFixedCal_t *cal)
{
	cal->valid = 1;
	return 0;
}
u8 BaroFixed_Compensate01Pa(s32 p, s32 t, const BaroFixedCal_t *cal, s32 *out)
{
	(void)p; (void)t; (void)cal;
	if (out) *out = 0;
	return BARO_FIXED_OK;
}

int main(void)
{
	BaroMeasure_Init(0);
	if (p_rate != TEST_EXPECTED_HZ || p_over != 8) {
		printf("FAIL pressure rate=%d over=%d\n", p_rate, p_over);
		return 1;
	}
	if (t_rate != 1 || t_over != 1 || start_mode != CONTINUOUS_P_AND_T) {
		printf("FAIL temp rate=%d over=%d start=%d\n", t_rate, t_over, start_mode);
		return 1;
	}
	// 未到采样时刻的普通等待不计入 defer，避免诊断统计失真。
	(void)BaroMeasure_Service(0, 0);
	if (BaroMeasure_GetDeferCount() != 0) {
		printf("FAIL ordinary wait defer=%u\n", BaroMeasure_GetDeferCount());
		return 1;
	}
	// 状态寄存器读取失败：只加 read_fail，不能同时误计 not_ready。
	ready_ret = 1;
	ready_bits = 0;
	(void)BaroMeasure_Service(5u * CLOCK_SYS_CLOCK_HZ,
							  5u * CLOCK_SYS_CLOCK_HZ + 100000u);
	if (BaroMeasure_GetReadFailCount() != 1
		|| BaroMeasure_GetNotReadyCount() != 0) {
		printf("FAIL ready fail rf=%u nr=%u\n",
			   BaroMeasure_GetReadFailCount(), BaroMeasure_GetNotReadyCount());
		return 1;
	}
	// 读取成功但压力未就绪：只加 not_ready，与读失败区分。
	ready_ret = 0;
	ready_bits = 0;
	(void)BaroMeasure_Service(5u * CLOCK_SYS_CLOCK_HZ
							  + CLOCK_SYS_CLOCK_HZ / TEST_EXPECTED_HZ,
							  5u * CLOCK_SYS_CLOCK_HZ
							  + CLOCK_SYS_CLOCK_HZ / TEST_EXPECTED_HZ + 100000u);
	if (BaroMeasure_GetNotReadyCount() != 1
		|| BaroMeasure_GetReadFailCount() != 1) {
		printf("FAIL not ready nr=%u rf=%u\n",
			   BaroMeasure_GetNotReadyCount(), BaroMeasure_GetReadFailCount());
		return 1;
	}
	// 已到期但本拍剩余时间不足以完成读取时才加 defer。
	(void)BaroMeasure_Service(5u * CLOCK_SYS_CLOCK_HZ
							  + 2u * CLOCK_SYS_CLOCK_HZ / TEST_EXPECTED_HZ,
							  5u * CLOCK_SYS_CLOCK_HZ
							  + 2u * CLOCK_SYS_CLOCK_HZ / TEST_EXPECTED_HZ + 100u);
	if (BaroMeasure_GetDeferCount() != 1) {
		printf("FAIL due defer=%u\n", BaroMeasure_GetDeferCount());
		return 1;
	}
	// 重试成功：首次未就绪后，下一次重试读到压力。
	BaroMeasure_Init(0);
	ready_ret = 0;
	ready_bits = 0;
	(void)BaroMeasure_Service(5u * CLOCK_SYS_CLOCK_HZ,
							  5u * CLOCK_SYS_CLOCK_HZ + 100000u);
	ready_bits = LPC2623_PRESSURE_READY;
	(void)BaroMeasure_Service(5u * CLOCK_SYS_CLOCK_HZ + 2u * CLOCK_SYS_CLOCK_HZ / 1000u,
							  5u * CLOCK_SYS_CLOCK_HZ + 2u * CLOCK_SYS_CLOCK_HZ / 1000u + 100000u);
	if (BaroMeasure_GetRetrySuccessCount() != 1) {
		printf("FAIL retry success=%u\n", BaroMeasure_GetRetrySuccessCount());
		return 1;
	}
	// 重试耗尽：连续未就绪后计一次整周期缺样。
	BaroMeasure_Init(0);
	ready_ret = 0;
	ready_bits = 0;
	{
		u32 t = 5u * CLOCK_SYS_CLOCK_HZ;
		int i;
		for (i = 0; i < 4; i++) {
			(void)BaroMeasure_Service(t, t + 100000u);
			t += 2u * CLOCK_SYS_CLOCK_HZ / 1000u;
		}
	}
	if (BaroMeasure_GetRetryExhaustedCount() != 1) {
		printf("FAIL retry exhausted=%u\n", BaroMeasure_GetRetryExhaustedCount());
		return 1;
	}

	// 阶段号：0 普通等待，1 普通查询，2 重试查询，3 温度，4 压力，5 温补，6 延后。
	BaroMeasure_Init(0);
	ready_ret = 0;
	ready_bits = 0;
	(void)BaroMeasure_Service(0, 0);
	if (BaroMeasure_GetLastStep() != 0) return 1;
	{
		u32 t = 5u * CLOCK_SYS_CLOCK_HZ;
		ready_bits = LPC2623_TEMP_READY | LPC2623_PRESSURE_READY;
		(void)BaroMeasure_Service(t, t + 100000u);
		if (BaroMeasure_GetLastStep() != 1) return 1;
		(void)BaroMeasure_Service(t + 1u, t + 100001u);
		if (BaroMeasure_GetLastStep() != 3) return 1;
		(void)BaroMeasure_Service(t + 2u, t + 100002u);
		if (BaroMeasure_GetLastStep() != 4) return 1;
		(void)BaroMeasure_Service(t + 3u, t + 100003u);
		if (BaroMeasure_GetLastStep() != 5) return 1;
	}
	BaroMeasure_Init(0);
	ready_bits = 0;
	(void)BaroMeasure_Service(5u * CLOCK_SYS_CLOCK_HZ,
							  5u * CLOCK_SYS_CLOCK_HZ + 100000u);
	(void)BaroMeasure_Service(5u * CLOCK_SYS_CLOCK_HZ + 2u * CLOCK_SYS_CLOCK_HZ / 1000u,
							  5u * CLOCK_SYS_CLOCK_HZ + 2u * CLOCK_SYS_CLOCK_HZ / 1000u + 100000u);
	if (BaroMeasure_GetLastStep() != 2) return 1;
	(void)BaroMeasure_Service(5u * CLOCK_SYS_CLOCK_HZ + 4u * CLOCK_SYS_CLOCK_HZ / 1000u,
							  5u * CLOCK_SYS_CLOCK_HZ + 4u * CLOCK_SYS_CLOCK_HZ / 1000u + 100u);
	if (BaroMeasure_GetLastStep() != 6) return 1;

	printf("PASS baro rate: pressure=%d Hz x%d, temp=%d Hz x%d, stats ok\n",
		   p_rate, p_over, t_rate, t_over);
	return 0;
}
