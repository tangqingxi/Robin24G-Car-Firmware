#include "ImuFloatBypass.h"
#include "FloatProbe.h"
#include "lib/include/stimer.h"
#include <math.h>

// 原飞控的校准常数；这里只用于 float 旁路复现，不改变控制路径。
static const float s_acc_off[3] = { -3.0f, -8.0f, -29.0f };
static const float s_acc_scale[3] = { 16436.0f, 16429.0f, 16357.0f };
static float s_lpf[3];
static u8 s_lpf_ok;

void ImuFloatBypass_Init(void)
{
	s_lpf[0] = 0.0f;
	s_lpf[1] = 0.0f;
	s_lpf[2] = 0.0f;
	s_lpf_ok = 0;
}

void ImuFloatBypass_Run(const ImuSample *sample)
{
	volatile float a0 = (float)sample->raw_acc[0];
	volatile float a1 = -(float)sample->raw_acc[1];
	volatile float a2 = -(float)sample->raw_acc[2];
	float mps2[3];
	float dt_s = (float)sample->dt_ticks / 24000000.0f;
	u32 t0 = clock_time();
	u32 elapsed;
	u32 i;

	for (i = 0; i < 3; i++) {
		float frd = (i == 0) ? a0 : ((i == 1) ? a1 : a2);
		float lsb = (frd - s_acc_off[i]) * s_acc_scale[i] / 16384.0f;
		float mg = lsb * 125.0f / 256.0f;

		mps2[i] = mg * 0.001f * 9.80665f;
		g_float_probe.bypass_acc_mps2[i] = mps2[i];
		g_float_probe.bypass_gyro_rad_s[i] =
			(float)sample->gyro_q10[i] / 1024.0f;
	}

	if (!s_lpf_ok) {
		s_lpf[0] = mps2[0];
		s_lpf[1] = mps2[1];
		s_lpf[2] = mps2[2];
		s_lpf_ok = 1;
	} else if (dt_s > 0.1f) {
		// 超过 100 ms 保持上一拍滤波值，与现有定点行为一致。
	} else if (dt_s > 0.0f) {
		float alpha = dt_s / (0.005305f + dt_s);

		for (i = 0; i < 3; i++) {
			s_lpf[i] += alpha * (mps2[i] - s_lpf[i]);
		}
	}

	for (i = 0; i < 3; i++) {
		g_float_probe.bypass_lpf_mps2[i] = s_lpf[i];
	}
	g_float_probe.bypass_dt_s = dt_s;

	elapsed = (u32)(clock_time() - t0);
	g_float_probe.bypass_count++;
	g_float_probe.bypass_sum_ticks += elapsed;
	if (elapsed > g_float_probe.bypass_max_ticks) {
		g_float_probe.bypass_max_ticks = elapsed;
	}
}
