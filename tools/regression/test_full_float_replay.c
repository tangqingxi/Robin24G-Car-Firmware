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

#define REPLAY_TICKS 600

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

static void cmd_for_tick(int i, int cmd[4])
{
	int phase = (i / 30) % 4;

	cmd[0] = 0;
	if (i < 160) {
		cmd[1] = cmd[2] = cmd[3] = 0;
		return;
	}
	switch (phase) {
	case 0:
		cmd[1] = 0; cmd[2] = 0; cmd[3] = 307;
		break;
	case 1:
		cmd[1] = 307; cmd[2] = 307; cmd[3] = -307;
		break;
	case 2:
		cmd[1] = -307; cmd[2] = -307; cmd[3] = 307;
		break;
	default:
		cmd[1] = 0; cmd[2] = 0; cmd[3] = -307;
		break;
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
	float fixed_q[REPLAY_TICKS][4];
	float fixed_pwm[REPLAY_TICKS][4];
	float float_q[REPLAY_TICKS][4];
	float float_pwm[REPLAY_TICKS][4];
	float max_q = 0.0f, max_pwm = 0.0f;
	int max_q_tick = 0, max_pwm_tick = 0;
	u8 ready = 0;
	int i, k;

	ImuMeasure_Init(&im);
	AttitudeEstimate_Init(&ae);
	AttitudeControl_Init(&ac);
	RateControl_Init(&rc);
	for (i = 0; i < REPLAY_TICKS; i++) {
		raw_for_tick(i);
		cmd_for_tick(i, cmd);
		g_now += FLIGHT_PERIOD_TICKS;
		if (ImuMeasure_Update(&im, &s)) continue;
		ready = AttitudeEstimate_Update(&ae, s.acc_mg, s.gyro_q10,
									   s.tick, s.dt_ticks);
		AttitudeControl_OnStick(&ac, cmd);
		AttitudeControl_Update(&ac, AttitudeEstimate_GetState(&ae));
		RateControl_Update(&rc, ac.tgt_rate, s.gyro_q10);
		MotorMixer_Mix(MotorMixer_Thrust(cmd[0]), rc.corr[0],
					   rc.corr[1], rc.corr[2], &mix);
		for (k = 0; k < 4; k++) fixed_q[i][k] = ae.att.q[k] / 32768.0f;
		fixed_pwm[i][0] = mix.front; fixed_pwm[i][1] = mix.rear;
		fixed_pwm[i][2] = mix.left; fixed_pwm[i][3] = mix.right;
	}

	FullFloatProto_Init();
	g_now = 0;
	for (i = 0; i < REPLAY_TICKS; i++) {
		raw_for_tick(i);
		cmd_for_tick(i, cmd);
		g_now += FLIGHT_PERIOD_TICKS;
		FullFloatProto_Run(&im, cmd);
		for (k = 0; k < 4; k++) {
			float_q[i][k] = FullFloatProto_Quat()[k];
			float_pwm[i][k] = FullFloatProto_Pwm()[k];
		}
	}
	for (i = 0; i < REPLAY_TICKS; i++) {
		for (k = 0; k < 4; k++) {
			float d = fabsf(float_q[i][k] - fixed_q[i][k]);
			float dp = fabsf(float_pwm[i][k] - fixed_pwm[i][k]);

			if (d > max_q) { max_q = d; max_q_tick = i; }
			if (dp > max_pwm) { max_pwm = dp; max_pwm_tick = i; }
		}
	}
	printf("ready=%u float_ready=%u\n", ready, FullFloatProto_Ready());
	printf("max_q_diff=%.6f at tick %d\n", max_q, max_q_tick);
	printf("max_pwm_diff=%.3f at tick %d\n", max_pwm, max_pwm_tick);
	printf("fixed_pwm=%u,%u,%u,%u\n",
		   (unsigned)fixed_pwm[REPLAY_TICKS - 1][0],
		   (unsigned)fixed_pwm[REPLAY_TICKS - 1][1],
		   (unsigned)fixed_pwm[REPLAY_TICKS - 1][2],
		   (unsigned)fixed_pwm[REPLAY_TICKS - 1][3]);
	printf("float_pwm=%.1f,%.1f,%.1f,%.1f\n",
		   float_pwm[REPLAY_TICKS - 1][0], float_pwm[REPLAY_TICKS - 1][1],
		   float_pwm[REPLAY_TICKS - 1][2], float_pwm[REPLAY_TICKS - 1][3]);
	return 0;
}
