/*
 * 角加速度/目标力矩全链主机回归（真实 FlightLoop 入口）。
 *
 * 覆盖：
 *   1. 解锁后同一控制拍能读取 α（Q16 rad/s²）和 τ（Q20 N·m）；
 *   2. α 的三轴正负号和限幅在真实入口生效；
 *   3. τ 使用占位惯量计算，tau_calibrated=0；
 *   4. 原 PWM 仍由 RateControl.corr → MotorMixer 输出，与 τ 无关；
 *   5. 失联后 α/τ 清零。
 * 传感器和姿态估计用主机桩，其余控制/安全/混控使用真实实现。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightLoop.h"
#include "FlightConfig.h"
#include "model.h"
#include "FlightSafety.h"
#include "RcInput.h"
#include "AttitudeControl.h"
#include "RateControl.h"
#include "MotorMixer.h"
#include "AttitudeEstimate.h"
#include "UserEuler.h"
#include "ImuMeasure.h"
#include "my_t3488.h"

/* 板端全局与低层桩。 */
unsigned short LFmotDuty;
unsigned short LBmotDuty;
unsigned short RBmotDuty;
unsigned short RFmotDuty;
volatile unsigned char uart_send_end = 1;

void User_pwm_init_func(void) {}
void Update4MotPwmDuty(void) {}
unsigned char UartTrySend(unsigned char *d, unsigned char n)
{
	(void)d;
	(void)n;
	return 1;
}

static u32 g_now = 1000000;
unsigned int clock_time(void) { return g_now; }

/* 本拍注入的角速度和目标角速度，均为 Q10 rad/s。 */
static int g_gyro[3];
static int g_target[3];

u8 t3488_bench_init(u8 lpf, u8 *rb)
{
	(void)lpf;
	if (rb) *rb = 3;
	return 0;
}

void ImuMeasure_Init(ImuMeasure *m) { memset(m, 0, sizeof(*m)); }
u8 ImuMeasure_Update(ImuMeasure *m, ImuSample *out)
{
	(void)m;
	memset(out, 0, sizeof(*out));
	out->tick = g_now;
	out->dt_ticks = FLIGHT_PERIOD_TICKS;
	out->gyro_q10[0] = g_gyro[0];
	out->gyro_q10[1] = g_gyro[1];
	out->gyro_q10[2] = g_gyro[2];
	return 0;
}

void AttitudeEstimate_Init(AttitudeEstimate *a) { memset(a, 0, sizeof(*a)); }
u8 AttitudeEstimate_Update(AttitudeEstimate *a, const s32 acc[3],
						   const s32 gyr[3], u32 tick, u32 dt)
{
	(void)a; (void)acc; (void)gyr; (void)tick; (void)dt;
	return 1;
}
u8 AttitudeEstimate_IsReady(const AttitudeEstimate *a) { (void)a; return 1; }
const euler_q_t *AttitudeEstimate_GetState(const AttitudeEstimate *a)
{
	static euler_q_t q;
	(void)a;
	memset(&q, 0, sizeof(q));
	q.q[0] = 32767;
	q.ready = 1;
	return &q;
}

/* 外环桩：本拍目标角速度直接取注入值，便于核对内环物理量。 */
void AttitudeControl_Init(AttitudeControl *ac) { memset(ac, 0, sizeof(*ac)); }
void AttitudeControl_OnStick(AttitudeControl *ac, const int cmd[4])
{
	(void)ac; (void)cmd;
}
void AttitudeControl_Inhibit(AttitudeControl *ac) { (void)ac; }
void AttitudeControl_ClearOutputs(AttitudeControl *ac)
{
	ac->tgt_rate[0] = 0;
	ac->tgt_rate[1] = 0;
	ac->tgt_rate[2] = 0;
}
void AttitudeControl_Update(AttitudeControl *ac, const euler_q_t *att)
{
	(void)att;
	ac->tgt_rate[0] = g_target[0];
	ac->tgt_rate[1] = g_target[1];
	ac->tgt_rate[2] = g_target[2];
}

static void fail(const char *what)
{
	printf("FAIL %s\n", what);
	exit(1);
}

static void step(void)
{
	g_now += FLIGHT_PERIOD_TICKS;
	FlightLoop_Process();
}

static void rc_packet(int throttle, unsigned short key)
{
	unsigned short fb = (unsigned short)(0x1000 + throttle * 10);
	FlightLoop_OnRcPacket(0x1000, 0x1000, fb, 0x1000, key);
}

int main(void)
{
	u8 armed;
	u16 pwm[4];
	s32 alpha[3];
	s32 tau[3];
	u8 inertia_valid, tau_calibrated;
	MotorMixerOutput expect;
	int corr[3];

	memset(g_gyro, 0, sizeof(g_gyro));
	memset(g_target, 0, sizeof(g_target));

	FlightLoop_Init();
	step();
	/* 低油门、三轴回中、解锁事件；等待一个完整控制拍后确认解锁。 */
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (!armed) fail("not armed");

	/* 油门回中，保持遥控包有效；注入 err=(1,-1,1) rad/s。 */
	g_target[0] = 1024;
	g_target[1] = -1024;
	g_target[2] = 1024;
	rc_packet(0, 0);
	step();

	FlightLoop_GetRateTorqueDiag(alpha, tau, &inertia_valid, &tau_calibrated);
	if (alpha[0] != 4 * 65536 || alpha[1] != -4 * 65536
		|| alpha[2] != 2 * 65536) {
		fail("flight alpha sign");
	}
	if (!inertia_valid) fail("inertia not valid");
	if (tau_calibrated != 0) fail("tau should be uncalibrated");
	if (tau[0] != 4 * MODEL_INERTIA_ROLL_Q20
		|| tau[1] != -4 * MODEL_INERTIA_PITCH_Q20
		|| tau[2] != 2 * MODEL_INERTIA_YAW_Q20) {
		fail("flight tau value");
	}

	/* 原 PWM 路径：corr 仍按旧增益，τ 不参与混控。 */
	corr[0] = (1024 * FLIGHT_KP_Q8) >> 8;
	corr[1] = (-1024 * FLIGHT_KP_Q8) >> 8;
	corr[2] = (1024 * FLIGHT_YAW_KP_Q8) >> 8;
	MotorMixer_Mix(MotorMixer_Thrust(0), corr[0], corr[1], corr[2], &expect);
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (pwm[0] != expect.front || pwm[1] != expect.rear
		|| pwm[2] != expect.left || pwm[3] != expect.right) {
		printf("FAIL pwm changed: got %u/%u/%u/%u want %u/%u/%u/%u\n",
			   pwm[0], pwm[1], pwm[2], pwm[3],
			   expect.front, expect.rear, expect.left, expect.right);
		return 1;
	}

	/* 大误差：α 在真实入口限幅到 ±32 rad/s²，PWM 仍按旧路径。 */
	g_target[0] = 102400;
	g_target[1] = -102400;
	g_target[2] = 102400;
	rc_packet(0, 0);
	step();
	FlightLoop_GetRateTorqueDiag(alpha, tau, &inertia_valid, &tau_calibrated);
	if (alpha[0] != FLIGHT_ALPHA_LIMIT_Q16
		|| alpha[1] != -FLIGHT_ALPHA_LIMIT_Q16
		|| alpha[2] != FLIGHT_ALPHA_LIMIT_Q16) {
		fail("flight alpha limit");
	}
	if (tau[0] != 32 * MODEL_INERTIA_ROLL_Q20
		|| tau[1] != -32 * MODEL_INERTIA_PITCH_Q20
		|| tau[2] != 32 * MODEL_INERTIA_YAW_Q20) {
		fail("flight tau at alpha limit");
	}
	/* 留一份限幅拍结果用于最终打印，清零后再核对安全门。 */
	{
		s32 alpha_saved[3];
		s32 tau_saved[3];

		memcpy(alpha_saved, alpha, sizeof(alpha_saved));
		memcpy(tau_saved, tau, sizeof(tau_saved));

		/* 停止遥控包，等待指令/链路超时；安全门应把 α/τ 清零。 */
		for (int i = 0; i < 130; i++) {
			step();
		}
		FlightLoop_GetRateTorqueDiag(alpha, tau, &inertia_valid,
									 &tau_calibrated);
		if (alpha[0] || alpha[1] || alpha[2]
			|| tau[0] || tau[1] || tau[2]) {
			fail("link loss did not clear alpha/tau");
		}
		FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
		if (armed) fail("still armed after link loss");

		printf("PASS rate torque flow: alpha=(%d,%d,%d) Q16, "
			   "tau=(%d,%d,%d) Q20, calibrated=%u, pwm unchanged, "
			   "link loss cleared alpha/tau\n",
			   alpha_saved[0], alpha_saved[1], alpha_saved[2],
			   tau_saved[0], tau_saved[1], tau_saved[2], tau_calibrated);
	}
	return 0;
}
