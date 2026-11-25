#include "ImuFloatReplace.h"
#include "FloatProbe.h"
#include "FlightConfig.h"
#include "lib/include/stimer.h"

// 每轴校准和 SI 合并系数：每拍只做乘加，不做常量除法。
static const float s_acc_coeff[3] = {
	16436.0f * 125.0f * 0.001f * 9.80665f / (16384.0f * 256.0f),
	16429.0f * 125.0f * 0.001f * 9.80665f / (16384.0f * 256.0f),
	16357.0f * 125.0f * 0.001f * 9.80665f / (16384.0f * 256.0f)
};
static const float s_acc_off[3] = { -3.0f, -8.0f, -29.0f };
static const float s_gyro_coeff = 279.0f / 262144.0f;
static const float s_gyro_bias_q6[3] = { -93.0f, -232.0f, -381.0f };
static const float s_mps2_to_mg = 1000.0f / 9.80665f;
static const float s_inv_clock = 1.0f / 24000000.0f;

static float s_lpf[3];
static float s_alpha;
static u32 s_alpha_dt_us;
static u8 s_lpf_ok;

static s32 float_to_s32(float v)
{
	return (s32)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

void ImuFloatReplace_Init(void)
{
	s_lpf[0] = 0.0f;
	s_lpf[1] = 0.0f;
	s_lpf[2] = 0.0f;
	s_alpha = 0.0f;
	s_alpha_dt_us = 0;
	s_lpf_ok = 0;
}

void ImuFloatReplace_Run(ImuSample *sample)
{
	volatile float raw0 = (float)sample->raw_acc[0];
	volatile float raw1 = (float)sample->raw_acc[1];
	volatile float raw2 = (float)sample->raw_acc[2];
	volatile float g0 = (float)sample->raw_gyro[0];
	volatile float g1 = -(float)sample->raw_gyro[1];
	volatile float g2 = -(float)sample->raw_gyro[2];
	float acc_frd[3];
	float gyro_frd[3];
	float mps2[3];
	float rad_s[3];
	float dt_s = (float)sample->dt_ticks * s_inv_clock;
	u32 dt_us = (sample->dt_ticks + FLIGHT_TICKS_PER_US / 2)
				/ FLIGHT_TICKS_PER_US;
	u32 t0 = clock_time();
	u32 elapsed;
	u32 i;

	// 首次浮点转换之前开始计时。
	acc_frd[0] = raw0;
	acc_frd[1] = -raw1;
	acc_frd[2] = -raw2;
	gyro_frd[0] = g0;
	gyro_frd[1] = g1;
	gyro_frd[2] = g2;
	for (i = 0; i < 3; i++) {
		float bias_lsb = s_gyro_bias_q6[i] / 64.0f;
		float gyro_q10;

		mps2[i] = (acc_frd[i] - s_acc_off[i]) * s_acc_coeff[i];
		gyro_q10 = (gyro_frd[i] - bias_lsb) * (s_gyro_coeff * 1024.0f);
		rad_s[i] = gyro_q10 / 1024.0f;
		g_float_probe.replace_acc_mps2[i] = mps2[i];
		g_float_probe.replace_gyro_rad_s[i] = rad_s[i];
	}

	if (!s_lpf_ok) {
		s_lpf[0] = mps2[0];
		s_lpf[1] = mps2[1];
		s_lpf[2] = mps2[2];
		s_lpf_ok = 1;
	} else if (sample->dt_ticks > (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US) {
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
		g_float_probe.replace_lpf_mps2[i] = s_lpf[i];
		sample->acc_mg[i] = float_to_s32(s_lpf[i] * s_mps2_to_mg);
		sample->gyro_q10[i] = float_to_s32(rad_s[i] * 1024.0f);
		g_float_probe.replace_acc_mg[i] = sample->acc_mg[i];
		g_float_probe.replace_gyro_q10[i] = sample->gyro_q10[i];
	}
	g_float_probe.replace_dt_s = dt_s;

	elapsed = (u32)(clock_time() - t0);
	g_float_probe.replace_count++;
	g_float_probe.replace_sum_ticks += elapsed;
	if (elapsed > g_float_probe.replace_max_ticks) {
		g_float_probe.replace_max_ticks = elapsed;
	}
}
