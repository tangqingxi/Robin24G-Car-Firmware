#include "BaroMeasure.h"
#include "BaroFixed.h"
#include "FlightConfig.h"
#include "PressSen_Lpc2623.h"

// 默认 1 Hz；诊断构建可定义 C_BARO_SAMPLE_HZ=8 切到原生 8 Hz。
#ifndef C_BARO_SAMPLE_HZ
#define C_BARO_SAMPLE_HZ 1
#endif
#define BARO_PERIOD_TICKS (CLOCK_SYS_CLOCK_HZ / C_BARO_SAMPLE_HZ)
#define BARO_START_TICKS (5u * CLOCK_SYS_CLOCK_HZ)
#define BARO_MAX_AGE_TICKS (2500u * FLIGHT_TICKS_PER_MS)
#define BARO_STEP_BUDGET_TICKS (1000u * FLIGHT_TICKS_PER_US)
#define BARO_RETRY_TICKS (2u * FLIGHT_TICKS_PER_MS)
#define BARO_RETRY_MAX 3u
#ifndef C_BARO_TEMP_AVG3
#define C_BARO_TEMP_AVG3 0
#endif

typedef enum {
	BARO_WAIT,
	BARO_READ_TEMP,
	BARO_READ_PRESSURE,
	BARO_COMPENSATE
} BaroMeasurePhase;

static BaroFixedCal_t s_cal;
static BaroMeasureSample s_sample;
static u32 s_next_poll;
static u32 s_temp_tick;
static u32 s_pressure_tick;
static s32 s_temp;
static s32 s_pressure;
static BaroMeasurePhase s_phase;
static u8 s_have_temp;
static u8 s_pressure_ready;
static u32 s_defer_count;
static u32 s_not_ready_count;
static u32 s_read_fail_count;
static u32 s_retry_count;
static u32 s_retry_success;
static u32 s_retry_exhausted;
static u32 s_temp_update_count;
static u8 s_last_step;
static s32 s_temp_hist[3];
static u8 s_temp_pos;
static u8 s_temp_n;
static s32 s_temp_used;

void BaroMeasure_Init(u32 now)
{
	s_cal.valid = 0;
	s_sample.sequence = 0;
	s_phase = BARO_WAIT;
	s_have_temp = 0;
	s_defer_count = 0;
	s_not_ready_count = 0;
	s_read_fail_count = 0;
	s_retry_count = 0;
	s_retry_success = 0;
	s_retry_exhausted = 0;
	s_temp_update_count = 0;
	s_last_step = 0;
	s_temp_pos = 0;
	s_temp_n = 0;
	s_temp_used = 0;
	if (LPC2623_CheckId()) {
		return;
	}
	// 气压采样率与软件查询周期共用 C_BARO_SAMPLE_HZ；保持 8 倍过采样。
	LPC2623_rateset(PRESSURE_SENSOR, C_BARO_SAMPLE_HZ, 8);
	// 温度保持 1 Hz，温补复用最新有效温度。
	LPC2623_rateset(TEMPERATURE_SENSOR, 1, 1);
	LPC2623_start_continuous(CONTINUOUS_P_AND_T);
	// 初始化在第一控制拍之前完成；读不到有效校准时保留手动飞行。
	BaroFixed_LoadCalibration(&s_cal);
	s_next_poll = now + BARO_START_TICKS;
}

// 每次最多推进一步。采集和温补分别执行，测量模块不触碰姿态和油门。
u8 BaroMeasure_Service(u32 now, u32 next_control_tick)
{
	u8 ready;
	s32 result;

	s_last_step = 0;
	if (!s_cal.valid) {
		return 0;
	}
	// 普通等待不计入 defer；只有测量步骤已到期时才检查余量。
	if (s_phase == BARO_WAIT && (s32)(now - s_next_poll) < 0) {
		return 0;
	}
	if ((s32)(next_control_tick - now) < (s32)BARO_STEP_BUDGET_TICKS) {
		s_defer_count++;
		s_last_step = 6u; // 到期但余量不足
		return 0;
	}

	switch (s_phase) {
	case BARO_WAIT:
		if ((s32)(now - s_next_poll) < 0) {
			return 0;
		}
		s_last_step = s_retry_count ? 2u : 1u;
		s_next_poll = now + BARO_PERIOD_TICKS;
		if (LPC2623_ReadReady(&ready) == 0) {
			s_pressure_ready = (ready & LPC2623_PRESSURE_READY) != 0;
			if (s_pressure_ready) {
				if (s_retry_count) s_retry_success++;
				s_retry_count = 0;
			} else {
				s_not_ready_count++;
				if (s_retry_count < BARO_RETRY_MAX) {
					// 有界短重试，不放宽整个采样周期。
					s_retry_count++;
					s_next_poll = now + BARO_RETRY_TICKS;
				} else {
					s_retry_count = 0;
					s_retry_exhausted++;
					s_next_poll = now + BARO_PERIOD_TICKS;
				}
			}
			if (ready & LPC2623_TEMP_READY) {
				s_phase = BARO_READ_TEMP;
			} else if (s_pressure_ready) {
				s_phase = BARO_READ_PRESSURE;
			}
		} else {
			// 状态寄存器读取失败：只计 read_fail，不改 not_ready。
			s_read_fail_count++;
		}
		return 1;
	case BARO_READ_TEMP:
		s_last_step = 3u;
		if (LPC2623_ReadTempRaw(&s_temp) == 0) {
			s_temp_tick = now;
			s_have_temp = 1;
			s_temp_update_count++;
#if C_BARO_TEMP_AVG3
			// 只在读到新有效温度时更新最近三点平均。
			s_temp_hist[s_temp_pos] = s_temp;
			s_temp_pos = (u8)((s_temp_pos + 1u) % 3u);
			if (s_temp_n < 3u) s_temp_n++;
			{
				s32 sum = 0;
				u8 i;
				for (i = 0; i < s_temp_n; i++) sum += s_temp_hist[i];
				s_temp_used = sum / (s32)s_temp_n;
			}
#else
			s_temp_used = s_temp;
#endif
		} else {
			s_read_fail_count++;
		}
		s_phase = s_pressure_ready ? BARO_READ_PRESSURE : BARO_WAIT;
		return 1;
	case BARO_READ_PRESSURE:
		s_last_step = 4u;
		if (LPC2623_ReadRaw(&s_pressure) == 0) {
			s_pressure_tick = now;
			s_phase = BARO_COMPENSATE;
		} else {
			s_read_fail_count++;
			s_phase = BARO_WAIT;
		}
		return 1;
	case BARO_COMPENSATE:
		s_last_step = 5u;
		s_phase = BARO_WAIT;
		if (s_have_temp && (u32)(now - s_temp_tick) <= BARO_MAX_AGE_TICKS
			&& (u32)(now - s_pressure_tick) <= BARO_PERIOD_TICKS
			&& BaroFixed_Compensate01Pa(s_pressure, s_temp_used, &s_cal, &result) == BARO_FIXED_OK) {
			s_sample.pressure_01pa = result;
			s_sample.raw_pressure = s_pressure;
			s_sample.raw_temp = s_temp;
			s_sample.temp_tick = s_temp_tick;
			s_sample.tick = s_pressure_tick;
			s_retry_count = 0;
			if (++s_sample.sequence == 0) s_sample.sequence = 1;
		}
		return 1;
	}
	return 0;
}

u32 BaroMeasure_GetDeferCount(void) { return s_defer_count; }
u32 BaroMeasure_GetNotReadyCount(void) { return s_not_ready_count; }
u32 BaroMeasure_GetReadFailCount(void) { return s_read_fail_count; }
u32 BaroMeasure_GetRetrySuccessCount(void) { return s_retry_success; }
u32 BaroMeasure_GetRetryExhaustedCount(void) { return s_retry_exhausted; }
u32 BaroMeasure_GetTempUpdateCount(void) { return s_temp_update_count; }
u8 BaroMeasure_GetLastStep(void) { return s_last_step; }

u8 BaroMeasure_GetSample(u32 now, BaroMeasureSample *out)
{
	if (!s_sample.sequence || (u32)(now - s_sample.tick) > BARO_MAX_AGE_TICKS) {
		return 0;
	}
	*out = s_sample;
	return 1;
}
