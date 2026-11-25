#include "ImuFloatBypass.h"
#include "FloatProbe.h"
#include "FlightConfig.h"
#include "lib/include/stimer.h"

// 每轴校准和 SI 合并系数：避免每拍重复做常量除法。
static const float s_acc_coeff[3] = {
	16436.0f * 125.0f * 0.001f * 9.80665f / (16384.0f * 256.0f),
	16429.0f * 125.0f * 0.001f * 9.80665f / (16384.0f * 256.0f),
	16357.0f * 125.0f * 0.001f * 9.80665f / (16384.0f * 256.0f)
};
static const float s_acc_off[3] = { -3.0f, -8.0f, -29.0f };
static const float s_gyro_scale = 1.0f / 1024.0f;
static const float s_inv_clock = 1.0f / 24000000.0f;

static float s_lpf[3];
static u32 s_alpha_dt_us;
static float s_alpha;
static u8 s_lpf_ok;

void ImuFloatBypass_Init(void)
{
	s_lpf[0] = 0.0f;
	s_lpf[1] = 0.0f;
	s_lpf[2] = 0.0f;
	s_alpha_dt_us = 0;
	s_alpha = 0.0f;
	s_lpf_ok = 0;
}

void ImuFloatBypass_Run(const ImuSample *sample)
{
	volatile float raw0 = (float)sample->raw_acc[0];
	volatile float raw1 = (float)sample->raw_acc[1];
	volatile float raw2 = (float)sample->raw_acc[2];
	float frd[3];
	float mps2[3];
	float dt_s = (float)sample->dt_ticks * s_inv_clock;
	u32 dt_us = (sample->dt_ticks + FLIGHT_TICKS_PER_US / 2)
				/ FLIGHT_TICKS_PER_US;
	u32 t_all = clock_time();
	u32 t_cal;
	u32 t_lpf;
	u32 elapsed;
	u32 i;

	// 首次浮点转换之前开始计时。
	frd[0] = raw0;
	frd[1] = -raw1;
	frd[2] = -raw2;
	for (i = 0; i < 3; i++) {
		mps2[i] = (frd[i] - s_acc_off[i]) * s_acc_coeff[i];
		g_float_probe.bypass_acc_mps2[i] = mps2[i];
		g_float_probe.bypass_gyro_rad_s[i] =
			(float)sample->gyro_q10[i] * s_gyro_scale;
	}
	t_cal = clock_time();
	elapsed = (u32)(t_cal - t_all);
	g_float_probe.bypass_cal_sum_ticks += elapsed;
	if (elapsed > g_float_probe.bypass_cal_max_ticks) {
		g_float_probe.bypass_cal_max_ticks = elapsed;
	}

	if (!s_lpf_ok) {
		s_lpf[0] = mps2[0];
		s_lpf[1] = mps2[1];
		s_lpf[2] = mps2[2];
		s_lpf_ok = 1;
	} else if (dt_s > 0.1f) {
		// 超过 100 ms 保持上一拍滤波值。
	} else if (dt_s > 0.0f) {
		if (dt_us + 50 < s_alpha_dt_us || dt_us > s_alpha_dt_us + 50) {
			float tau = (float)C_ACC_LPF_TAU_US * 0.000001f;
			float dt = (float)dt_us * 0.000001f;

			s_alpha = dt / (tau + dt);
			s_alpha_dt_us = dt_us;
		}
		for (i = 0; i < 3; i++) {
			s_lpf[i] += s_alpha * (mps2[i] - s_lpf[i]);
		}
	}

	for (i = 0; i < 3; i++) {
		g_float_probe.bypass_lpf_mps2[i] = s_lpf[i];
	}
	g_float_probe.bypass_dt_s = dt_s;
	t_lpf = clock_time();
	elapsed = (u32)(t_lpf - t_cal);
	g_float_probe.bypass_lpf_sum_ticks += elapsed;
	if (elapsed > g_float_probe.bypass_lpf_max_ticks) {
		g_float_probe.bypass_lpf_max_ticks = elapsed;
	}

	elapsed = (u32)(clock_time() - t_all);
	g_float_probe.bypass_count++;
	g_float_probe.bypass_sum_ticks += elapsed;
	if (elapsed > g_float_probe.bypass_max_ticks) {
		g_float_probe.bypass_max_ticks = elapsed;
	}
}
