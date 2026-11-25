#include <stdio.h>
#include <string.h>
#include "FloatProbe.h"
#include "ImuFloatBypass.h"

volatile FloatProbeResult g_float_probe;
static unsigned int now;

unsigned int clock_time(void) { return ++now; }

static int closef(float a, float b)
{
	float d = a - b;
	return d > -1e-5f && d < 1e-5f;
}

int main(void)
{
	ImuSample s;
	float first;
	int fail = 0;

	memset((void *)&g_float_probe, 0, sizeof(g_float_probe));
	ImuFloatBypass_Init();
	memset(&s, 0, sizeof(s));
	s.raw_acc[0] = 100;
	s.raw_acc[1] = 8;
	s.raw_acc[2] = 2100;
	s.gyro_q10[0] = 1024;
	s.gyro_q10[1] = -2048;
	s.gyro_q10[2] = 0;
	s.dt_ticks = 0;
	ImuFloatBypass_Run(&s);
	first = g_float_probe.bypass_lpf_mps2[0];
	if (!closef(first, g_float_probe.bypass_acc_mps2[0])) {
		puts("FAIL first lpf");
		fail = 1;
	}
	if (!closef(g_float_probe.bypass_gyro_rad_s[0], 1.0f)
		|| !closef(g_float_probe.bypass_gyro_rad_s[1], -2.0f)) {
		puts("FAIL gyro SI");
		fail = 1;
	}

	now += 5u * 24000u;
	s.dt_ticks = 5u * 24000u;
	s.raw_acc[0] = 200;
	ImuFloatBypass_Run(&s);
	if (closef(g_float_probe.bypass_lpf_mps2[0], first)) {
		puts("FAIL 5ms lpf did not update");
		fail = 1;
	}
	first = g_float_probe.bypass_lpf_mps2[0];

	now += 105u * 24000u;
	s.dt_ticks = 105u * 24000u;
	s.raw_acc[0] = 300;
	ImuFloatBypass_Run(&s);
	if (!closef(g_float_probe.bypass_lpf_mps2[0], first)) {
		puts("FAIL 105ms lpf changed");
		fail = 1;
	}

	now += 5u * 24000u;
	s.dt_ticks = 5u * 24000u;
	s.raw_acc[0] = 400;
	ImuFloatBypass_Run(&s);
	if (closef(g_float_probe.bypass_lpf_mps2[0], first)) {
		puts("FAIL recovery lpf");
		fail = 1;
	}

	if (g_float_probe.bypass_count != 4
		|| g_float_probe.bypass_sum_ticks < g_float_probe.bypass_max_ticks
		|| g_float_probe.bypass_cal_sum_ticks == 0
		|| g_float_probe.bypass_lpf_sum_ticks == 0) {
		puts("FAIL bypass timing");
		fail = 1;
	}
	puts(fail ? "FAIL bypass replay" : "PASS bypass replay: calibration, LPF, 105ms hold, recovery");
	return fail;
}
