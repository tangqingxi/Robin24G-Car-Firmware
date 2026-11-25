#include "FullFloatProto.h"
#include "FlightConfig.h"
#include "MotorMixer.h"
#include "FloatProbe.h"
#include "lib/include/stimer.h"
#include <math.h>

// 诊断链固定使用同一组校准常数，只做浮点乘加。
static const float s_acc_coeff[3] = {
	16436.0f * 125.0f * 0.001f * 9.80665f / (16384.0f * 256.0f),
	16429.0f * 125.0f * 0.001f * 9.80665f / (16384.0f * 256.0f),
	16357.0f * 125.0f * 0.001f * 9.80665f / (16384.0f * 256.0f)
};
static const float s_acc_off[3] = { -3.0f, -8.0f, -29.0f };
static const float s_gyro_coeff = 279.0f / 262144.0f;
static const float s_gyro_bias_q6[3] = { -93.0f, -232.0f, -381.0f };
static const float s_rad_to_q10 = 1024.0f;

static float s_q[4];
static float s_lpf[3];
static float s_gyro_prev[3];
static float s_alpha;
static u32 s_alpha_dt_us;
static u8 s_lpf_ok;
static u8 s_ready;
static u8 s_have_prev;

static float s_pwm[4];

static float clampf(float v, float lim)
{
	if (v > lim) return lim;
	if (v < -lim) return -lim;
	return v;
}

static void quat_init_from_accel(const float a[3])
{
	float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
	float ax;

	if (n < 0.3f) return;
	ax = a[0] / n;
	// 无 libm 的简化初值：小角度俯仰，横滚由后续修正收敛。
	s_q[0] = 1.0f;
	s_q[1] = 0.0f;
	s_q[2] = clampf(ax * 0.5f, 0.5f);
	s_q[3] = 0.0f;
	s_ready = 1;
}

void FullFloatProto_Init(void)
{
	u8 i;

	for (i = 0; i < 4; i++) s_q[i] = 0.0f;
	s_q[0] = 1.0f;
	for (i = 0; i < 3; i++) {
		s_lpf[i] = 0.0f;
		s_gyro_prev[i] = 0.0f;
		s_pwm[i] = 0.0f;
	}
	s_alpha = 0.0f;
	s_alpha_dt_us = 0;
	s_lpf_ok = 0;
	s_pwm[3] = 0.0f;
	s_ready = 0;
	s_have_prev = 0;
}

u8 FullFloatProto_Run(ImuMeasure *imu, const int cmd[4])
{
	ImuSample s;
	float acc[3], gyro[3], a_norm, ax, ay, az;
	float q0, q1, q2, q3, ex, ey, ez, kp, dt;
	float roll_t, pitch_t, sr, cr, sp, cp;
	float tx, ty, tz, crx, cry, crz;
	float tgt[3], corr[3], dr, dp, dy;
	float thr, mf, mr, ml, mm, lo, hi, scale;
	u32 t0, t_imu, t_att, t_ctrl, t_mix;
	u32 i;

	t0 = clock_time();
	if (ImuMeasure_ReadRaw(imu, &s)) return 0;
	t_imu = clock_time();

	acc[0] = (float)s.raw_acc[0];
	acc[1] = -(float)s.raw_acc[1];
	acc[2] = -(float)s.raw_acc[2];
	for (i = 0; i < 3; i++) {
		acc[i] = (acc[i] - s_acc_off[i]) * s_acc_coeff[i];
		gyro[i] = (((float)((i == 1 || i == 2)
			? -(float)s.raw_gyro[i] : (float)s.raw_gyro[i]))
			- s_gyro_bias_q6[i] / 64.0f) * s_gyro_coeff;
	}
	if (!s_lpf_ok) {
		for (i = 0; i < 3; i++) s_lpf[i] = acc[i];
		s_lpf_ok = 1;
	} else if (s.dt_ticks <= (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US) {
		u32 dt_us = (s.dt_ticks + FLIGHT_TICKS_PER_US / 2)
					/ FLIGHT_TICKS_PER_US;

		if (s.dt_ticks > 0
			&& (dt_us + 50 < s_alpha_dt_us || dt_us > s_alpha_dt_us + 50)) {
			float tau = (float)C_ACC_LPF_TAU_US * 0.000001f;
			float dt = (float)dt_us * 0.000001f;

			s_alpha = dt / (tau + dt);
			s_alpha_dt_us = dt_us;
		}
		if (s.dt_ticks > 0) {
			for (i = 0; i < 3; i++)
				s_lpf[i] += s_alpha * (acc[i] - s_lpf[i]);
		}
	}
	if (!s_ready) quat_init_from_accel(s_lpf);

	dt = (float)s.dt_ticks / 24000000.0f;
	if (!s_have_prev) dt = 0.0f;
	if (s.dt_ticks > (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US) {
		// 超过 100 ms：本拍不推进四元数，保留上一拍姿态。
		dt = 0.0f;
	}
	s_have_prev = 1;
	q0 = s_q[0]; q1 = s_q[1]; q2 = s_q[2]; q3 = s_q[3];
	a_norm = sqrtf(s_lpf[0] * s_lpf[0] + s_lpf[1] * s_lpf[1]
				   + s_lpf[2] * s_lpf[2]);
	if (a_norm > 0.3f) {
		ax = s_lpf[0] / a_norm;
		ay = s_lpf[1] / a_norm;
		az = s_lpf[2] / a_norm;
		ex = ay * (2.0f * (q1 * q2 + q0 * q3))
			- az * (2.0f * (q0 * q1 - q2 * q3));
		ey = az * (2.0f * (q0 * q2 + q1 * q3))
			- ax * (2.0f * (q1 * q2 - q0 * q3));
		ez = ax * (2.0f * (q0 * q1 + q2 * q3))
			- ay * (2.0f * (q0 * q2 - q1 * q3));
		kp = 0.5f;
		gyro[0] += kp * ex;
		gyro[1] += kp * ey;
		gyro[2] += kp * ez;
	}
	if (dt > 0.0f) {
		float half = 0.5f * dt;

		s_q[0] += half * (-q1 * gyro[0] - q2 * gyro[1] - q3 * gyro[2]);
		s_q[1] += half * ( q0 * gyro[0] + q2 * gyro[2] - q3 * gyro[1]);
		s_q[2] += half * ( q0 * gyro[1] - q1 * gyro[2] + q3 * gyro[0]);
		s_q[3] += half * ( q0 * gyro[2] + q1 * gyro[1] - q2 * gyro[0]);
		a_norm = sqrtf(s_q[0] * s_q[0] + s_q[1] * s_q[1]
					   + s_q[2] * s_q[2] + s_q[3] * s_q[3]);
		if (a_norm > 0.0f) {
			s_q[0] /= a_norm; s_q[1] /= a_norm;
			s_q[2] /= a_norm; s_q[3] /= a_norm;
		}
	}
	for (i = 0; i < 3; i++) s_gyro_prev[i] = gyro[i];
	t_att = clock_time();

	// 目标角：0.01° 转弧度，30° 对应 0.5236 rad。
	roll_t = ((float)cmd[3] / FLIGHT_STICK_MAX)
			 * ((float)FLIGHT_MAX_TILT_DEG100
				* (3.14159265f / 18000.0f));
	pitch_t = -((float)cmd[2] / FLIGHT_STICK_MAX)
			  * ((float)FLIGHT_MAX_TILT_DEG100
				 * (3.14159265f / 18000.0f));
	sr = roll_t; cr = 1.0f - 0.5f * roll_t * roll_t;
	sp = pitch_t; cp = 1.0f - 0.5f * pitch_t * pitch_t;
	tx = sp; ty = -sr * cp; tz = -cr * cp;
	q0 = s_q[0]; q1 = s_q[1]; q2 = s_q[2]; q3 = s_q[3];
	ax = 2.0f * (q0 * q2 - q1 * q3);
	ay = -2.0f * (q0 * q1 + q2 * q3);
	az = 2.0f * (q1 * q1 + q2 * q2) - 1.0f;
	crx = ty * az - tz * ay;
	cry = tz * ax - tx * az;
	tgt[0] = clampf(crx * ((float)FLIGHT_ATT_KP_Q8 / 256.0f),
					(float)FLIGHT_RATE_LIMIT_Q10 / 1024.0f);
	tgt[1] = clampf(cry * ((float)FLIGHT_ATT_KP_Q8 / 256.0f),
					(float)FLIGHT_RATE_LIMIT_Q10 / 1024.0f);
	tgt[2] = ((float)cmd[1] / FLIGHT_STICK_MAX)
			 * ((float)FLIGHT_YAW_RATE_MAX_Q10 / 1024.0f);
	for (i = 0; i < 3; i++) {
		float err = tgt[i] - gyro[i];
		float gain = (i == 2) ? (float)FLIGHT_YAW_KP_Q8
							  : (float)FLIGHT_KP_Q8;
		corr[i] = clampf(err * gain / 256.0f,
						 (float)FLIGHT_CORR_LIMIT_Q10 / 1024.0f);
	}
	t_ctrl = clock_time();

	thr = (float)MotorMixer_Thrust(cmd[0]);
	// corr 为 rad/s；原 Q10×Q16>>16 等价于乘 Q16 后除 64。
	dr = corr[0] * (float)MOTOR_ROLL_DIFF_GAIN_Q16 / 64.0f;
	dp = corr[1] * (float)MOTOR_PITCH_DIFF_GAIN_Q16 / 64.0f;
	dy = corr[2] * (float)MOTOR_YAW_DIFF_GAIN_Q16 / 64.0f;
	dr = clampf(dr, MOTOR_DIFF_LIMIT);
	dp = clampf(dp, MOTOR_DIFF_LIMIT);
	dy = clampf(dy, MOTOR_DIFF_LIMIT);
	mf = thr + dp - dy; mr = thr - dp - dy;
	ml = thr + dr + dy; mm = thr - dr + dy;
	lo = mf; if (mr < lo) lo = mr; if (ml < lo) lo = ml; if (mm < lo) lo = mm;
	hi = mf; if (mr > hi) hi = mr; if (ml > hi) hi = ml; if (mm > hi) hi = mm;
	scale = 1.0f;
	if (hi > MOTOR_PWM_MAX && hi > thr) scale = (MOTOR_PWM_MAX - thr) / (hi - thr);
	if (lo < MOTOR_PWM_MIN_RUN && lo < thr) {
		float s2 = (thr - MOTOR_PWM_MIN_RUN) / (thr - lo);
		if (s2 < scale) scale = s2;
	}
	if (scale < 0.0f) scale = 0.0f;
	if (scale < 1.0f) {
		dr *= scale; dp *= scale; dy *= scale;
		mf = thr + dp - dy; mr = thr - dp - dy;
		ml = thr + dr + dy; mm = thr - dr + dy;
	}
	mf = clampf(mf, MOTOR_PWM_MAX); mr = clampf(mr, MOTOR_PWM_MAX);
	ml = clampf(ml, MOTOR_PWM_MAX); mm = clampf(mm, MOTOR_PWM_MAX);
	if (mf < MOTOR_PWM_MIN_RUN) mf = MOTOR_PWM_MIN_RUN;
	if (mr < MOTOR_PWM_MIN_RUN) mr = MOTOR_PWM_MIN_RUN;
	if (ml < MOTOR_PWM_MIN_RUN) ml = MOTOR_PWM_MIN_RUN;
	if (mm < MOTOR_PWM_MIN_RUN) mm = MOTOR_PWM_MIN_RUN;
	s_pwm[0] = mf; s_pwm[1] = mr; s_pwm[2] = ml; s_pwm[3] = mm;
	t_mix = clock_time();

	g_float_probe.full_count++;
	g_float_probe.full_imu_ticks = t_imu - t0;
	g_float_probe.full_att_ticks = t_att - t_imu;
	g_float_probe.full_ctrl_ticks = t_ctrl - t_att;
	g_float_probe.full_mix_ticks = t_mix - t_ctrl;
	g_float_probe.full_total_ticks = t_mix - t0;
	if (g_float_probe.full_total_ticks > g_float_probe.full_max_ticks)
		g_float_probe.full_max_ticks = g_float_probe.full_total_ticks;
	for (i = 0; i < 4; i++) {
		g_float_probe.full_q[i] = s_q[i];
		g_float_probe.full_pwm[i] = s_pwm[i];
	}
	return 1;
}

u8 FullFloatProto_Ready(void) { return s_ready; }
const float *FullFloatProto_Quat(void) { return s_q; }
const float *FullFloatProto_Pwm(void) { return s_pwm; }
