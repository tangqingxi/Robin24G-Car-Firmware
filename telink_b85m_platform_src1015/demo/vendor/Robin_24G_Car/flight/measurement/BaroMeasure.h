#ifndef BARO_MEASURE_H
#define BARO_MEASURE_H

#include <types.h>

typedef struct __attribute__((aligned(4))) {
	u32 ready_max_us;
	u32 pressure_max_us;
	u32 temp_max_us;
	u32 compensate_max_us;
} BaroMeasureTiming;

typedef struct __attribute__((aligned(4))) {
	s32 pressure_01pa;
	s32 raw_pressure;
	s32 raw_temp;
	u32 tick;
	u32 sequence;
	u32 temp_tick;
} BaroMeasureSample;

typedef struct {
	u8 prs_cfg;
	u8 tmp_cfg;
	u8 meas_cfg;
	u8 prs_ok;
	u8 tmp_ok;
	u8 meas_ok;
} BaroMeasureConfig;

void BaroMeasure_Init(u32 now);
u8 BaroMeasure_Service(u32 now, u32 next_control_tick);
u8 BaroMeasure_GetSample(u32 now, BaroMeasureSample *out);
u32 BaroMeasure_GetDeferCount(void);
u32 BaroMeasure_GetNotReadyCount(void);
u32 BaroMeasure_GetReadFailCount(void);
u32 BaroMeasure_GetRetrySuccessCount(void);
u32 BaroMeasure_GetRetryExhaustedCount(void);
u32 BaroMeasure_GetTempUpdateCount(void);
u8 BaroMeasure_GetLastStep(void);
void BaroMeasure_GetTiming(BaroMeasureTiming *out);
void BaroMeasure_GetConfigRegs(u8 *prs_cfg, u8 *tmp_cfg, u8 *meas_cfg);
void BaroMeasure_GetConfig(BaroMeasureConfig *out);

#endif
