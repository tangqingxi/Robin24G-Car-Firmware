/*
 * 目标力矩驱动四路 PWM 的全链回归（真实 FlightLoop 入口）。
 *
 * 覆盖：
 *   1. 解锁后同一控制拍得到 α、τ，并实际进入 MotorMixer 分配；
 *   2. 实际四路 PWM 与按同一 τ 手工调用分配器的结果一致；
 *   3. roll/pitch/yaw 三轴差动方向正确；
 *   4. 覆盖 model.h 的 roll 惯量后，同一角速度误差下实际 PWM 差动变大；
 *   5. 失联后 α/τ 清零且四路 PWM 为 0。
 * 传感器和姿态估计用主机桩，控制/安全/分配使用真实实现。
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

/* 外环桩：本拍目标角速度直接取注入值。 */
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
void AttitudeControl_Update(AttitudeControl *ac, const euler_q_t *att,
							unsigned char armed, s32 total_thrust_q16,
							u32 dt_ticks)
{
	(void)armed; (void)total_thrust_q16; (void)dt_ticks;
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
	s32 alpha_saved[3];
	s32 tau_saved[3];
	u8 tau_calibrated;
	MotorMixerOutput expect;
	int roll_diff;

	memset(g_gyro, 0, sizeof(g_gyro));
	memset(g_target, 0, sizeof(g_target));

	FlightLoop_Init();
	step();
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step();
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (!armed) fail("not armed");

	/* err=(1,1,1) rad/s；roll/pitch/yaw 分别得到 30/18/19 rad/s²。 */
	g_target[0] = 1024;
	g_target[1] = 1024;
	g_target[2] = 1024;
	rc_packet(0, 0);
	step();

	FlightLoop_GetRateTorqueDiag(alpha, tau, &tau_calibrated);
	if (alpha[0] != 30 * 65536 || alpha[1] != 18 * 65536
		|| alpha[2] != 19 * 65536) {
		fail("flight alpha");
	}
	if (tau[0] != 30 * MODEL_INERTIA_ROLL_Q20
		|| tau[1] != 18 * MODEL_INERTIA_PITCH_Q20
		|| tau[2] != 19 * MODEL_INERTIA_YAW_Q20) {
		fail("flight tau");
	}
	memcpy(alpha_saved, alpha, sizeof(alpha_saved));
	memcpy(tau_saved, tau, sizeof(tau_saved));

	MotorMixer_AllocateThrust(MotorMixer_ManualThrustQ16(0), tau, &expect);
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (pwm[0] != expect.front || pwm[1] != expect.rear
		|| pwm[2] != expect.left || pwm[3] != expect.right) {
		printf("FAIL pwm allocator mismatch got %u/%u/%u/%u want %u/%u/%u/%u\n",
			   pwm[0], pwm[1], pwm[2], pwm[3],
			   expect.front, expect.rear, expect.left, expect.right);
		return 1;
	}
	if (!(pwm[2] > pwm[3] && pwm[0] > pwm[1]
		  && (int)pwm[2] + pwm[3] > (int)pwm[0] + pwm[1])) {
		fail("flight pwm direction");
	}

	/* 同一角速度误差下，覆盖 roll 惯量必须放大实际 left-right 差动。 */
	roll_diff = (int)pwm[2] - (int)pwm[3];
#if MODEL_INERTIA_ROLL_Q20 == 74
	if (roll_diff < 20) fail("inertia override did not increase roll diff");
#else
	if (roll_diff < 8) fail("default roll diff too small");
#endif

	/* 停止遥控包，等待指令/链路超时；安全门应清零 α/τ 和 PWM。 */
	for (int i = 0; i < 130; i++) {
		step();
	}
	FlightLoop_GetRateTorqueDiag(alpha, tau, &tau_calibrated);
	if (alpha[0] || alpha[1] || alpha[2]
		|| tau[0] || tau[1] || tau[2]) {
		fail("link loss did not clear alpha/tau");
	}
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (armed) fail("still armed after link loss");
	if (pwm[0] || pwm[1] || pwm[2] || pwm[3]) {
		fail("link loss did not zero pwm");
	}

	printf("PASS rate torque flow: alpha=(%d,%d,%d) Q16, "
		   "tau=(%d,%d,%d) Q20, pwm=%u/%u/%u/%u, roll_diff=%d, "
		   "link loss cleared\n",
		   alpha_saved[0], alpha_saved[1], alpha_saved[2],
		   tau_saved[0], tau_saved[1], tau_saved[2],
		   expect.front, expect.rear, expect.left, expect.right,
		   roll_diff);
	return 0;
}
