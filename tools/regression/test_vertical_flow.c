/*
 * 垂向飞控 200 Hz 全链主机回归（主机侧，正常飞控入口）。
 *
 * 通过真实 FlightLoop_Process / RcInput / FlightSafety / MotorMixer 走一遍：
 *   1. 8 s 气压零点后，非中位油门和已有垂速时按 K3 按键切入；
 *   2. 首拍输出与切入前一致，目标高度只锁一次；
 *   3. 高度低于/高于目标时修正方向正确；
 *   4. 长按 K3 只触发一次，第二次按键平滑交回手动；
 *   5. 气压过期后停止修正并交回；
 *   6. 失联和急停时四路输出清零。
 * 传感器与姿态用主机桩，气压样本按 64 Hz 通过 BaroMeasure 桩注入。
 * 所有代码注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightLoop.h"
#include "FlightConfig.h"
#include "FlightSafety.h"
#include "VerticalControl.h"
#include "BaroHb.h"
#include "BaroTelemetry.h"
#include "BaroVerticalEstimate.h"
#include "RcInput.h"
#include "AttitudeControl.h"
#include "AttitudeEstimate.h"
#include "UserEuler.h"
#include "ImuMeasure.h"
#include "MotorMixer.h"
#include "my_t3488.h"

const VerticalControl *FlightLoop_VerticalTestState(void);

/* 板端全局与低层桩。 */
unsigned short LFmotDuty;
unsigned short LBmotDuty;
unsigned short RBmotDuty;
unsigned short RFmotDuty;
volatile unsigned char uart_send_end = 1;

void User_pwm_init_func(void) {}
void Update4MotPwmDuty(void) {}
static char g_ftb[256];
static unsigned g_ftb_len;
unsigned char UartTrySend(unsigned char *d, unsigned char n)
{
	if (n > 3 && memcmp(d, "FTB,", 4) == 0 && n < sizeof(g_ftb)) {
		memcpy(g_ftb, d, n);
		g_ftb[n] = 0;
		g_ftb_len = n;
	}
	return 1;
}

/* 可调板端时间。 */
static u32 g_now = 1000000;
unsigned int clock_time(void) { return g_now; }

/* IMU / 姿态桩：固定返回有效读数和就绪姿态。 */
u8 t3488_bench_init(u8 lpf, u8 *rb)
{
	(void)lpf;
	if (rb) *rb = 3;
	return 0;
}

u8 ImuMeasure_Update(ImuMeasure *m, ImuSample *out)
{
	(void)m;
	memset(out, 0, sizeof(*out));
	out->tick = g_now;
	out->dt_ticks = FLIGHT_PERIOD_TICKS;
	return 0;
}

void ImuMeasure_Init(ImuMeasure *m) { memset(m, 0, sizeof(*m)); }

void AttitudeEstimate_Init(AttitudeEstimate *a) { memset(a, 0, sizeof(*a)); }
/* 单拍姿态更新失败注入，用于验证故障上锁沿会复位 K3。 */
static u8 g_att_fail_once;
u8 AttitudeEstimate_Update(AttitudeEstimate *a, const s32 acc[3],
						   const s32 gyr[3], u32 tick, u32 dt)
{
	(void)a; (void)acc; (void)gyr; (void)tick; (void)dt;
	if (g_att_fail_once) {
		g_att_fail_once = 0;
		return 0;
	}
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

/* 姿态/角速度控制桩：差动为零，便于直接核对油门混控。 */
void AttitudeControl_Init(AttitudeControl *ac) { memset(ac, 0, sizeof(*ac)); }
void AttitudeControl_OnStick(AttitudeControl *ac, const int cmd[4])
{
	(void)ac; (void)cmd;
}
void AttitudeControl_Inhibit(AttitudeControl *ac) { (void)ac; }
void AttitudeControl_ClearOutputs(AttitudeControl *ac) { (void)ac; }
void AttitudeControl_Update(AttitudeControl *ac, const euler_q_t *att,
							unsigned char armed, s32 total_thrust_q16,
							u32 dt_ticks)
{
	(void)armed; (void)total_thrust_q16; (void)dt_ticks;
	(void)att;
	ac->tgt_rate[0] = 0;
	ac->tgt_rate[1] = 0;
	ac->tgt_rate[2] = 0;
}
/* 气压测量桩：按 64 Hz 注入当前压力，tick 使用当前板端时间。 */
static u32 g_baro_next;
static u32 g_baro_seq;
static s32 g_baro_pa = 1000000;
static u8 g_baro_off;

void BaroMeasure_Init(u32 now) { g_baro_next = now; g_baro_seq = 0; }
u8 BaroMeasure_Service(u32 now, u32 next_tick)
{
	(void)now; (void)next_tick;
	return 1;
}
u8 BaroMeasure_GetSample(u32 now, BaroMeasureSample *out)
{
	if (g_baro_off) return 0;
	if ((s32)(now - g_baro_next) < 0) return 0;
	g_baro_next += CLOCK_SYS_CLOCK_HZ / 64u;
	out->pressure_01pa = g_baro_pa;
	out->raw_pressure = 0;
	out->raw_temp = 0;
	out->tick = now;
	out->temp_tick = now;
	out->sequence = ++g_baro_seq;
	return 1;
}

static void fail(const char *what)
{
	printf("FAIL %s\n", what);
	exit(1);
}

static void step1(void)
{
	g_now += FLIGHT_PERIOD_TICKS;
	FlightLoop_Process();
}

static void run(int n)
{
	for (int i = 0; i < n; i++) step1();
}

/* cmd[0] 为油门 -307..307；其余通道中位。 */
static void rc_packet(int throttle, unsigned short key)
{
	unsigned short fb = (unsigned short)(0x1000 + throttle * 10);
	FlightLoop_OnRcPacket(0x1000, 0x1000, fb, 0x1000, key);
}

/* 保持遥控链路有效，同时推进控制拍。 */
static void run_keepalive(int n, int throttle, unsigned short key)
{
	for (int i = 0; i < n; i++) {
		if (i % 30 == 0) rc_packet(throttle, key);
		step1();
	}
}

static u16 pwm0(void) { return LFmotDuty; }
static int pwm_equal(u16 v)
{
	return LFmotDuty == v && LBmotDuty == v
		&& RBmotDuty == v && RFmotDuty == v;
}

/* 取 FTB 末尾 4 个 K3 事件字段：event,prev_cn,first_cn,age_ms。 */
static void ftb_k3_event(int out[4])
{
	char buf[256];
	char *tok[96];
	int n = 0;
	char *p;

	out[0] = out[1] = out[2] = out[3] = -1;
	if (!g_ftb_len) return;
	strncpy(buf, g_ftb, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (p = strtok(buf, ","); p && n < 96; p = strtok(NULL, ",")) {
		tok[n++] = p;
	}
	if (n < 4) return;
	for (int i = 0; i < 4; i++) out[i] = atoi(tok[n - 4 + i]);
}

/* 手动总推力 → 四路等 PWM 参考值。 */
static u16 thrust_of(int cmd)
{
	MotorMixerOutput o;
	s32 tau[3] = { 0, 0, 0 };

	memset(&o, 0, sizeof(o));
	MotorMixer_AllocateThrust(MotorMixer_ManualThrustQ16(cmd), tau, &o);
	return o.front;
}

int main(void)
{
	const VerticalControl *st;
	u8 armed;
	u16 pwm[4];
	s32 h, vz;
	u32 tick;
	s32 entry_pa;
	s32 entry_h;
	s32 entry_pwm;
	u32 base_enter;

	FlightLoop_Init();

	/* 8 s 静置零点。 */
	run(1750);
	if (!BaroVerticalEstimate_GetControl(g_now, &h, &vz, &tick)) fail("zero not ready");
	if (h < -50 || h > 50) fail("zero height not near 0");

	/* 解锁，然后切到中位油门 0。 */
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step1();
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (!armed) fail("not armed");
	rc_packet(0, 0);
	step1();
	if (!pwm_equal(thrust_of(0))) fail("manual throttle pwm");

	/* 同包改杆切入：上一拍油门 150，下一包同一拍把油门改到中位并按 K3。
	 * 首拍必须继承上一拍请求总推力，当前中位杆只给目标垂速 0。 */
	rc_packet(150, 0);
	step1();
	run_keepalive(10, 150, 0);
	entry_pwm = pwm0();
	rc_packet(0, FLIGHT_EVENT_DEMO);
	step1();
	st = FlightLoop_VerticalTestState();
	if (st->mode != VERTICAL_ACTIVE) fail("same-packet k3 did not enter");
	if (st->base_throttle < 149 || st->base_throttle > 151)
		fail("same-packet k3 base throttle");
	if (!pwm_equal((u16)entry_pwm))
		fail("same-packet entry inherited thrust jump");
	if (VerticalControl_GetTargetVzUpQ16(st) != 0)
		fail("same-packet entry target vz");
	{
		int ev[4];
		s32 want_cn = (MotorMixer_ManualThrustQ16(150) * 100 + 32768) >> 16;

		g_ftb_len = 0;
		run(25);
		ftb_k3_event(ev);
		if (ev[0] != VERTICAL_EVENT_ENTRY
			|| abs(ev[1] - want_cn) > 1 || abs(ev[2] - want_cn) > 1) {
			printf("FAIL FTB entry event=%d/%d/%d want=%d/%d\n",
				   ev[0], ev[1], ev[2], VERTICAL_EVENT_ENTRY, want_cn);
			return 1;
		}
	}
	rc_packet(0, 0);
	step1();
	rc_packet(0, FLIGHT_EVENT_DEMO);
	step1();
	{
		int ev[4];

		g_ftb_len = 0;
		run(25);
		ftb_k3_event(ev);
		if (ev[0] != VERTICAL_EVENT_KEY_EXIT) {
			printf("FAIL FTB key exit event=%d\n", ev[0]);
			return 1;
		}
	}
	run_keepalive(80, 0, 0);
	if (st->mode != VERTICAL_OFF) fail("same-packet entry did not return");
	rc_packet(0, 0);
	step1();

	/* 制造向上垂速：压力阶跃升高约 0.43 m，再运行 0.6 s。 */
	entry_pa = g_baro_pa;
	g_baro_pa = entry_pa - 50;
	run_keepalive(120, 0, 0);
	if (!BaroVerticalEstimate_GetControl(g_now, &h, &vz, &tick)) fail("baro lost before entry");
	if (vz <= 0) fail("vz not positive before entry");

	/* 非中位油门、有垂速时按 K3：首拍输出与切入前一致。 */
	entry_pwm = pwm0();
	base_enter = st->enter_count;
	rc_packet(0, FLIGHT_EVENT_DEMO);
	step1();
	st = FlightLoop_VerticalTestState();
	if (st->mode != VERTICAL_ACTIVE) fail("k3 did not enter");
	entry_h = st->target_h_q16;
	if (st->base_throttle != 0 || st->trim != 0) fail("entry latch");
	if (!pwm_equal((u16)entry_pwm)) fail("first frame throttle jump");

	/* 长按：重复同一个按键沿不应再次触发。 */
	run_keepalive(60, 0, FLIGHT_EVENT_DEMO);
	if (st->mode != VERTICAL_ACTIVE || st->enter_count != base_enter + 1)
		fail("long press retriggered");

	/* 目标高度只锁一次：改变气压后目标保持不变。 */
	g_baro_pa = entry_pa - 120;
	run_keepalive(120, 0, FLIGHT_EVENT_DEMO);
	if (st->target_h_q16 != entry_h) fail("target relocked");

	/* 下降到目标以下：修正为正，输出加推力。 */
	g_baro_pa = entry_pa + 300;
	run_keepalive(600, 0, 0);
	if (st->trim <= 0) fail("low does not add thrust");
	if (pwm0() <= thrust_of(0)) fail("low pwm not increased");

	/* 先归零 K3 积分/目标，再单独验证“高于目标减推力”，避免低侧
	 * 积分残留掩盖高压侧的符号。 */
	rc_packet(0, FLIGHT_EVENT_DEMO);
	step1();
	if (st->mode != VERTICAL_RETURN) fail("reset return failed");
	run_keepalive(120, 0, 0);
	if (st->mode != VERTICAL_OFF) fail("reset did not finish");
	rc_packet(0, FLIGHT_EVENT_DEMO);
	step1();
	if (st->mode != VERTICAL_ACTIVE) fail("high re-enter failed");

	/* 上升到目标以上：修正为负，输出减推力。 */
	g_baro_pa = entry_pa - 500;
	run_keepalive(600, 0, 0);
	if (st->trim >= 0) fail("high does not reduce thrust");
	if (pwm0() >= thrust_of(0)) fail("high pwm not reduced");

	/* 第二次按键：立即停止修正，平滑交回手动。 */
	rc_packet(150, FLIGHT_EVENT_DEMO);
	step1();
	if (st->mode != VERTICAL_RETURN
		|| st->exit_reason != VERTICAL_EXIT_SECOND_KEY || st->trim != 0)
		fail("second key did not return");
	run_keepalive(120, 150, 0);
	if (st->mode != VERTICAL_OFF) fail("return did not finish");
	if (!pwm_equal(thrust_of(150))) fail("return output not manual");

	/* 重新切入后让气压过期：应停止修正并平滑交回。 */
	rc_packet(150, FLIGHT_EVENT_DEMO);
	step1();
	if (st->mode != VERTICAL_ACTIVE) fail("re-enter failed");
	g_baro_off = 1;
	run_keepalive(700, 150, 0);
	if (st->mode != VERTICAL_OFF
		|| st->exit_reason != VERTICAL_EXIT_BARO_INVALID)
		fail("baro expiry did not return");
	{
		int ev[4];

		ftb_k3_event(ev);
		if (ev[0] != VERTICAL_EVENT_BARO_EXIT) {
			printf("FAIL FTB baro exit event=%d\n", ev[0]);
			return 1;
		}
	}
	g_baro_off = 0;
	g_baro_next = g_now;

	/* 恢复不到 130 拍时 K3 应拒绝，待窗口填满后必须重新按键。 */
	run_keepalive(120, 150, 0);
	rc_packet(150, FLIGHT_EVENT_DEMO);
	step1();
	if (st->mode != VERTICAL_OFF || st->reject_reason != VERTICAL_REJECT_BARO)
		fail("K3 admitted before window ready");
	run_keepalive(20, 150, 0);
	rc_packet(150, FLIGHT_EVENT_DEMO);
	step1();
	if (st->mode != VERTICAL_ACTIVE) fail("re-enter after recovery failed");
	/* 停止遥控包，检查失联。 */
	run(150); /* 0.75 s 无遥控包 */
	if (!pwm_equal(0)) fail("link loss did not zero pwm");

	/* 重新建立链路、解锁并切入，再送急停包。 */
	rc_packet(-307, 0);
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	run(30);
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (!armed) fail("re-arm failed");
	rc_packet(150, 0);
	step1();
	run_keepalive(120, 150, 0);
	rc_packet(150, FLIGHT_EVENT_DEMO);
	step1();
	if (st->mode != VERTICAL_ACTIVE) fail("enter before estop failed");
	rc_packet(150, FLIGHT_EVENT_ESTOP);
	if (!pwm_equal(0)) fail("estop did not zero pwm immediately");
	step1();
	if (!pwm_equal(0)) fail("estop pwm not held at zero");

	/* 上锁中位后低杆解锁：同包带 K3、以及解锁/K3 分包同一控制拍，
	 * 都不得让锁存请求或上一拍推力在解锁首拍接管，四路必须为 0。 */
	rc_packet(-307, 0);
	step1();
	rc_packet(0, 0);
	step1();
	run_keepalive(10, 0, 0);
	rc_packet(-307, FLIGHT_EVENT_UNLOCK | FLIGHT_EVENT_DEMO);
	step1();
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (!armed) fail("unlock + K3 same packet did not arm");
	if (st->mode != VERTICAL_OFF) fail("K3 took over on unlock same packet");
	if (!pwm_equal(0)) fail("unlock + K3 same packet pwm nonzero");

	rc_packet(0, FLIGHT_EVENT_ESTOP);
	rc_packet(-307, 0);
	step1();
	rc_packet(0, 0);
	step1();
	run_keepalive(10, 0, 0);
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	rc_packet(-307, FLIGHT_EVENT_DEMO);
	step1();
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (!armed) fail("unlock + K3 split packet did not arm");
	if (st->mode != VERTICAL_OFF) fail("K3 took over on unlock split packet");
	if (!pwm_equal(0)) fail("unlock + K3 split packet pwm nonzero");

	/* K3 激活 → 姿态更新单拍失败（垂向计算之后才上锁）→ 下一拍
	 * 最低杆解锁：K3 必须已被关闭，四路为 0。 */
	rc_packet(-307, 0);
	step1();
	rc_packet(-307, FLIGHT_EVENT_DEMO);
	step1();
	if (st->mode != VERTICAL_ACTIVE) fail("fault case K3 not active");
	g_att_fail_once = 1;
	step1();
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (armed) fail("attitude fault did not lock");
	if (st->mode != VERTICAL_OFF) fail("K3 not reset in fault lock tick");
	if (!pwm_equal(0)) fail("attitude fault pwm not zero");
	rc_packet(-307, 0);
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	step1();
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (!armed) fail("fault next-tick unlock did not arm");
	if (st->mode != VERTICAL_OFF) fail("K3 survived attitude fault lock");
	if (!pwm_equal(0)) fail("fault next-tick unlock pwm nonzero");

	/* 解锁首拍：−250 低杆边界和最低杆解锁后同拍收到中杆包都必须
	 * 先输出四路 0，下一拍才恢复正常手动推力。 */
	rc_packet(0, FLIGHT_EVENT_ESTOP);
	rc_packet(0, 0);
	step1();
	rc_packet(-250, FLIGHT_EVENT_UNLOCK);
	step1();
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (!armed) fail("unlock at -250 boundary failed");
	if (!pwm_equal(0)) fail("unlock at -250 first tick pwm nonzero");
	step1();
	if (pwm0() == 0) fail("manual -250 did not resume after first tick");

	rc_packet(0, FLIGHT_EVENT_ESTOP);
	rc_packet(0, 0);
	step1();
	rc_packet(-307, FLIGHT_EVENT_UNLOCK);
	rc_packet(0, 0);
	step1();
	FlightLoop_GetDiagStatus(&armed, pwm, 0, 0);
	if (!armed) fail("unlock at min stick + center packet failed");
	if (!pwm_equal(0)) fail("unlock center same tick pwm nonzero");
	rc_packet(0, 0);
	step1();
	if (!pwm_equal(thrust_of(0)))
		fail("center manual did not resume after unlock first tick");

	printf("PASS vertical flow: unlock first tick rejects K3 same/split packet\n");
	printf("PASS vertical flow: attitude fault lock closes K3 on next unlock\n");
	printf("PASS vertical flow: unlock first tick zero at -250/center same tick\n");
	printf("PASS vertical flow: entry, first frame, lock once, direction, return\n");
	printf("PASS vertical flow: baro expiry, link loss and estop zero pwm\n");
	return 0;
}
