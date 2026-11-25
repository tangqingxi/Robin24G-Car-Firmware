#include <stdio.h>
#include <string.h>
#include "FloatProbe.h"
#include "ImuFloatReplace.h"

volatile FloatProbeResult g_float_probe;
static unsigned int now;

unsigned int clock_time(void) { return ++now; }

static int phases_within_total(void)
{
	u32 phases = g_float_probe.replace_acc_cal_sum_ticks
		+ g_float_probe.replace_gyro_cal_sum_ticks
		+ g_float_probe.replace_alpha_sum_ticks
		+ g_float_probe.replace_lpf_sum_ticks
		+ g_float_probe.replace_conv_sum_ticks;

	return phases <= g_float_probe.replace_sum_ticks;
}

static int closef(float a, float b)
{
	float d = a - b;
	return d > -1e-3f && d < 1e-3f;
}

static void sample(ImuSample *s, short ax, short ay, short az,
				   short gx, short gy, short gz, u32 dt)
{
	memset(s, 0, sizeof(*s));
	s->raw_acc[0] = ax;
	s->raw_acc[1] = ay;
	s->raw_acc[2] = az;
	s->raw_gyro[0] = gx;
	s->raw_gyro[1] = gy;
	s->raw_gyro[2] = gz;
	s->dt_ticks = dt;
}

int main(void)
{
	ImuSample s;
	float first;
	int fail = 0;

	memset((void *)&g_float_probe, 0, sizeof(g_float_probe));
	ImuFloatReplace_Init();
	sample(&s, 100, 80, 2100, 0, 80, 0, 0);
	ImuFloatReplace_Run(&s);

	if (!(s.acc_mg[1] < 0 && s.acc_mg[2] < 0)) {
		puts("FAIL FRD acc direction");
		fail = 1;
	}
	if (!(g_float_probe.replace_gyro_rad_s[0] > 0.0f
		  && g_float_probe.replace_gyro_rad_s[1] < 0.0f)) {
		puts("FAIL FRD gyro direction/bias");
		fail = 1;
	}
	if (!closef(g_float_probe.replace_lpf_mps2[0],
				g_float_probe.replace_acc_mps2[0])) {
		puts("FAIL first lpf");
		fail = 1;
	}
	if (s.acc_mg[0] < 30 || s.acc_mg[0] > 70
		|| s.gyro_q10[0] < 1 || s.gyro_q10[0] > 10) {
		puts("FAIL first conversion range");
		fail = 1;
	}
	first = g_float_probe.replace_lpf_mps2[0];
	if (!phases_within_total()) {
		puts("FAIL first phase timing");
		fail = 1;
	}

	// 100 ms 边界：仍应更新低通。
	sample(&s, 200, 8, 2100, 0, 8, 0, 2400000);
	ImuFloatReplace_Run(&s);
	if (closef(g_float_probe.replace_lpf_mps2[0], first)) {
		puts("FAIL 100ms boundary did not update");
		fail = 1;
	}
	first = g_float_probe.replace_lpf_mps2[0];
	if (!phases_within_total()) {
		puts("FAIL 100ms phase timing");
		fail = 1;
	}

	// 105 ms 边界：保持上一拍。
	sample(&s, 300, 8, 2100, 0, 8, 0, 2520000);
	ImuFloatReplace_Run(&s);
	if (!closef(g_float_probe.replace_lpf_mps2[0], first)) {
		puts("FAIL 105ms boundary did not hold");
		fail = 1;
	}

	// 读失败后恢复：空一拍后 5 ms 有效样本。
	sample(&s, 400, 8, 2100, 0, 8, 0, 120000);
	ImuFloatReplace_Run(&s);
	if (closef(g_float_probe.replace_lpf_mps2[0], first)) {
		puts("FAIL recovery did not update");
		fail = 1;
	}

	if (!phases_within_total()) {
		puts("FAIL 105ms/recovery phase timing");
		fail = 1;
	}

	if (g_float_probe.replace_count != 4
		|| g_float_probe.replace_sum_ticks < g_float_probe.replace_max_ticks
		|| g_float_probe.replace_max_ticks == 0) {
		puts("FAIL replace timing");
		fail = 1;
	}
	puts(fail ? "FAIL replace replay" : "PASS replace replay: FRD, calibration, LPF, 100/105ms, recovery");
	return fail;
}
