#include <stdio.h>
#include <string.h>
#include <math.h>
#include "FlightConfig.h"
#include "ImuMeasure.h"
#include "AttitudeEstimate.h"
#include "AttitudeControl.h"
#include "RateControl.h"
#include "MotorMixer.h"
#include "FullFloatProto.h"
#include "FloatProbe.h"

volatile FloatProbeResult g_float_probe;
u32 clock_time(void);
unsigned short LFmotDuty, LBmotDuty, RBmotDuty, RFmotDuty;
void Update4MotPwmDuty(void) {}
static u32 g_now;
static short ra[3], rg[3];

u32 clock_time(void) { return ++g_now; }
u8 t3488_read_6axis(short *a, short *g)
{
	a[0] = ra[0]; a[1] = ra[1]; a[2] = ra[2];
	g[0] = rg[0]; g[1] = rg[1]; g[2] = rg[2];
	return 0;
}

static void raw_for_tick(int i)
{
	if (i < 160) {
		ra[0] = -22; ra[1] = 8; ra[2] = 2100;
		rg[0] = rg[1] = rg[2] = 0;
	} else {
		ra[0] = (short)(-22 + i % 17);
		ra[1] = (short)(8 + i % 11);
		ra[2] = (short)(2100 + i % 23);
		rg[0] = (short)(i % 7);
		rg[1] = (short)(i % 5);
		rg[2] = (short)(i % 3);
	}
}

int main(void)
{
	ImuMeasure im;
	ImuSample s;
	AttitudeEstimate ae;
	AttitudeControl ac;
	RateControl rc;
	MotorMixerOutput mix;
	int cmd[4] = { 0, 0, 0, 0 };
	float fq[4], fp[4], fixed_q[4];
	unsigned short fixed_pwm[4];
	float max_q = 0.0f, max_pwm = 0.0f;
	u8 ready = 0;
	int i;

	ImuMeasure_Init(&im);
	AttitudeEstimate_Init(&ae);
	AttitudeControl_Init(&ac);
	RateControl_Init(&rc);
	for (i = 0; i < 600; i++) {
		raw_for_tick(i);
		cmd[0] = 0;
		cmd[1] = (i >= 160) ? 100 : 0;
		cmd[2] = (i >= 160) ? 50 : 0;
		cmd[3] = (i >= 160) ? -40 : 0;
		g_now += FLIGHT_PERIOD_TICKS;
		if (ImuMeasure_Update(&im, &s)) continue;
		ready = AttitudeEstimate_Update(&ae, s.acc_mg, s.gyro_q10,
									   s.tick, s.dt_ticks);
		AttitudeControl_OnStick(&ac, cmd);
		AttitudeControl_Update(&ac, AttitudeEstimate_GetState(&ae));
		RateControl_Update(&rc, ac.tgt_rate, s.gyro_q10);
		MotorMixer_Mix(MotorMixer_Thrust(cmd[0]), rc.corr[0],
					   rc.corr[1], rc.corr[2], &mix);
	}
	for (i = 0; i < 4; i++) fixed_q[i] = ae.att.q[i] / 32768.0f;
	fixed_pwm[0] = mix.front; fixed_pwm[1] = mix.rear;
	fixed_pwm[2] = mix.left; fixed_pwm[3] = mix.right;

	FullFloatProto_Init();
	g_now = 0;
	for (i = 0; i < 600; i++) {
		raw_for_tick(i);
		cmd[1] = (i >= 160) ? 100 : 0;
		cmd[2] = (i >= 160) ? 50 : 0;
		cmd[3] = (i >= 160) ? -40 : 0;
		g_now += FLIGHT_PERIOD_TICKS;
		FullFloatProto_Run(&im, cmd);
	}
	for (i = 0; i < 4; i++) {
		float d = fabsf(FullFloatProto_Quat()[i] - fixed_q[i]);

		if (d > max_q) max_q = d;
		fp[i] = FullFloatProto_Pwm()[i];
	}
	for (i = 0; i < 4; i++) {
		float d = fabsf(fp[i] - (float)fixed_pwm[i]);

		if (d > max_pwm) max_pwm = d;
	}
	printf("ready=%u float_ready=%u max_q_diff=%.6f max_pwm_diff=%.3f\n",
		   ready, FullFloatProto_Ready(), max_q, max_pwm);
	printf("fixed_pwm=%u,%u,%u,%u float_pwm=%.1f,%.1f,%.1f,%.1f\n",
		   fixed_pwm[0], fixed_pwm[1], fixed_pwm[2], fixed_pwm[3],
		   fp[0], fp[1], fp[2], fp[3]);
	return 0;
}
