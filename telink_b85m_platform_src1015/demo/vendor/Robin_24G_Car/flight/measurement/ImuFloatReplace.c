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
static const float s_gyro_bias_lsb[3] = {
	-93.0f / 64.0f, -232.0f / 64.0f, -381.0f / 64.0f
};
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

static void record_ticks(volatile u32 *sum, volatile u32 *max, u32 value)
{
	*sum += value;
	if (value > *max) {
		*max = value;
	}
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
	float acc_frd[3];
	float gyro_frd[3];
	float mps2[3];
	float rad_s[3];
	float dt_s;
	u32 dt_us;
	u32 t0;
	u32 t_acc;
	u32 t_gyro;
	u32 t_lpf0;
	u32 t_lpf1;
	u32 t_conv0;
	u32 t_conv1;
	u32 elapsed;
	u32 i;

	// 计时起点放在首次 float 转换之前。
	t0 = clock_time();
	dt_s = (float)sample->dt_ticks * s_inv_clock;
	dt_us = (sample->dt_ticks + FLIGHT_TICKS_PER_US / 2)
			/ FLIGHT_TICKS_PER_US;

	acc_frd[0] = (float)sample->raw_acc[0];
	acc_frd[1] = -(float)sample->raw_acc[1];
	acc_frd[2] = -(float)sample->raw_acc[2];
	for (i = 0; i < 3; i++) {
		mps2[i] = (acc_frd[i] - s_acc_off[i]) * s_acc_coeff[i];
		g_float_probe.replace_acc_mps2[i] = mps2[i];
	}
	t_acc = clock_time();
	record_ticks(&g_float_probe.replace_acc_cal_sum_ticks,
				 &g_float_probe.replace_acc_cal_max_ticks, t_acc - t0);

	gyro_frd[0] = (float)sample->raw_gyro[0];
	gyro_frd[1] = -(float)sample->raw_gyro[1];
	gyro_frd[2] = -(float)sample->raw_gyro[2];
	for (i = 0; i < 3; i++) {
		rad_s[i] = (gyro_frd[i] - s_gyro_bias_lsb[i]) * s_gyro_coeff;
		g_float_probe.replace_gyro_rad_s[i] = rad_s[i];
	}
	t_gyro = clock_time();
	record_ticks(&g_float_probe.replace_gyro_cal_sum_ticks,
				 &g_float_probe.replace_gyro_cal_max_ticks, t_gyro - t_acc);

	if (!s_lpf_ok) {
		t_lpf0 = clock_time();
		s_lpf[0] = mps2[0];
		s_lpf[1] = mps2[1];
		s_lpf[2] = mps2[2];
		s_lpf_ok = 1;
		t_lpf1 = clock_time();
	} else if (sample->dt_ticks > (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US) {
		// 超过 100 ms 保持上一拍滤波值。
		t_lpf0 = clock_time();
		t_lpf1 = clock_time();
	} else if (dt_s > 0.0f) {
		u32 t_alpha0;
		u32 t_alpha1;

		if (dt_us + 50 < s_alpha_dt_us || dt_us > s_alpha_dt_us + 50) {
			float tau = (float)C_ACC_LPF_TAU_US * 0.000001f;
			float dt = (float)dt_us * 0.000001f;

			t_alpha0 = clock_time();
			s_alpha = dt / (tau + dt);
			s_alpha_dt_us = dt_us;
			t_alpha1 = clock_time();
			record_ticks(&g_float_probe.replace_alpha_sum_ticks,
						 &g_float_probe.replace_alpha_max_ticks,
						 t_alpha1 - t_alpha0);
		}
		t_lpf0 = clock_time();
		for (i = 0; i < 3; i++) {
			s_lpf[i] += s_alpha * (mps2[i] - s_lpf[i]);
		}
		t_lpf1 = clock_time();
	} else {
		t_lpf0 = clock_time();
		t_lpf1 = clock_time();
	}
	record_ticks(&g_float_probe.replace_lpf_sum_ticks,
				 &g_float_probe.replace_lpf_max_ticks, t_lpf1 - t_lpf0);

	t_conv0 = clock_time();
	for (i = 0; i < 3; i++) {
		g_float_probe.replace_lpf_mps2[i] = s_lpf[i];
		sample->acc_mg[i] = float_to_s32(s_lpf[i] * s_mps2_to_mg);
		sample->gyro_q10[i] = float_to_s32(rad_s[i] * 1024.0f);
		g_float_probe.replace_acc_mg[i] = sample->acc_mg[i];
		g_float_probe.replace_gyro_q10[i] = sample->gyro_q10[i];
	}
	g_float_probe.replace_dt_s = dt_s;
	t_conv1 = clock_time();
	record_ticks(&g_float_probe.replace_conv_sum_ticks,
				 &g_float_probe.replace_conv_max_ticks, t_conv1 - t_conv0);

	elapsed = (u32)(clock_time() - t0);
	g_float_probe.replace_count++;
	g_float_probe.replace_sum_ticks += elapsed;
	if (elapsed > g_float_probe.replace_max_ticks) {
		g_float_probe.replace_max_ticks = elapsed;
	}
}
