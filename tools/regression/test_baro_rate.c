#include <stdio.h>
#include "BaroMeasure.h"
#include "BaroFixed.h"
#include "PressSen_Lpc2623.h"

static int p_rate, p_over, t_rate, t_over;
static int start_mode;

u8 LPC2623_CheckId(void) { return 0; }
void LPC2623_rateset(uint8_t sensor, uint8_t rate, uint8_t over)
{
	if (sensor == PRESSURE_SENSOR) { p_rate = rate; p_over = over; }
	if (sensor == TEMPERATURE_SENSOR) { t_rate = rate; t_over = over; }
}
void LPC2623_start_continuous(u8 mode) { start_mode = mode; }
u8 LPC2623_ReadReady(u8 *bits) { if (bits) *bits = 0; return 0; }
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
	printf("PASS baro rate: pressure=%d Hz x%d, temp=%d Hz x%d\n",
		   p_rate, p_over, t_rate, t_over);
	return 0;
}
