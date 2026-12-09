/*
 * FlightLoop 真实启动路径回归（主机侧）。
 *
 * 输入静置加速度 -10 / 0 / -1010 mg（由校准逆算的原始计数送入
 * t3488_read_6axis），连续满足 500ms 后姿态应就绪；再送合法低油门
 * 0002 包，验证 FlightSafety 能解锁。
 *
 * 这个用例专门防止 still_sum 被写成无符号后，负加速度求平均导致
 * Euler_InitFromAccel 失败、永远不就绪。
 */
#include <stdio.h>
#include <string.h>

#include "FlightLoop.h"
#include "FlightConfig.h"
#include "UserEuler.h"

static u32 g_now = 1000000;
u32 clock_time(void) { return g_now; }

// PWM 桩
unsigned short LFmotDuty;
unsigned short LBmotDuty;
unsigned short RBmotDuty;
unsigned short RFmotDuty;
volatile unsigned char uart_send_end = 1;

#include "AttitudeTelemetry.h"

void FlightLoop_StartupTestQ(int out[4]);
static u32 g_start_tick;
static u32 g_last_att_ms;
static unsigned int g_att_frames;
static int g_bad_att;
static char g_mode_lines[8][40];
static int g_mode_n;

u8 UartTrySend(u8 *d, u8 n)
{
	char frame[80];
	char newline;
	u32 ms;
	int q[4], current_q[4];

	if (!uart_send_end) return 0;  // 模拟真实非阻塞 UART 忙时拒绝新帧
	if (n >= 5 && memcmp(d, "MODE,", 5) == 0) {
		if (g_mode_n < 8 && n < sizeof(g_mode_lines[0])) {
			memcpy(g_mode_lines[g_mode_n], d, n);
			g_mode_lines[g_mode_n][n] = 0;
			++g_mode_n;
		}
		return 1;
	}
	if (n < 4 || memcmp(d, "ATT ", 4) != 0) return 1;
	++g_att_frames;
	if (n >= sizeof(frame) || !uart_send_end) {
		g_bad_att = 1;
		return 1;
	}
	memcpy(frame, d, n);
	frame[n] = 0;
	if (sscanf(frame, "ATT t=%u rdy=1 q=%d/%d/%d/%d%c",
			   &ms, &q[0], &q[1], &q[2], &q[3], &newline) != 6
		|| newline != '\n' || ms != (g_now - g_start_tick) / FLIGHT_TICKS_PER_MS
		|| ms <= g_last_att_ms) {
		g_bad_att = 1;
		return 1;
	}
	FlightLoop_StartupTestQ(current_q);
	if (memcmp(q, current_q, sizeof(q)) != 0) g_bad_att = 1;
	g_last_att_ms = ms;
	return 1;
}

static int check_attitude_tick_wrap(void)
{
	euler_q_t att = {0};

	FlightLoop_StartupTestQ(att.q);
	att.ready = 1;
	g_now = 0xFFFFFFFFu - 10u * FLIGHT_PERIOD_TICKS;
	g_start_tick = g_now;
	g_last_att_ms = 0;
	g_att_frames = 0;
	AttitudeTelemetry_Init(g_now);
	for (int step = 0; step < 40; ++step) {
		g_now += FLIGHT_PERIOD_TICKS;
		AttitudeTelemetry_Service(g_now, &att);
	}
	return !g_bad_att && g_att_frames == 2 && g_last_att_ms == 200;
}
void User_pwm_init_func(void) {}
void Update4MotPwmDuty(void) {}

// 传感器桩：固定返回对应 -10/0/-1010 mg 的原始计数
static unsigned char read_ok = 0;
u8 t3488_bench_init(u8 lpf, u8 *rb) { (void)lpf; if (rb) *rb = 3; return 0; }
u8 t3488_read_6axis(short *a, short *g)
{
	a[0] = -22;
	a[1] = 8;
	a[2] = 2100;
	g[0] = 0;
	g[1] = 0;
	g[2] = 0;
	read_ok = 1;
	return 0;
}

unsigned char FlightLoop_StartupTestReady(void);
unsigned char FlightLoop_StartupTestArmed(void);
unsigned int FlightLoop_StartupTestStillN(void);
unsigned int FlightLoop_StartupTestStillTicks(void);
int FlightLoop_StartupTestLpf(int i);
void FlightLoop_StartupTestPwm(unsigned short out[4]);

static int pwm_all_zero(void)
{
	u16 pwm[4];

	FlightLoop_StartupTestPwm(pwm);
	return pwm[0] == 0 && pwm[1] == 0 && pwm[2] == 0 && pwm[3] == 0;
}

int main(void)
{
	int i;
	int ready = 0;

	g_start_tick = g_now;
	FlightLoop_Init();

	// K3 模式切换：锁桨、姿态未就绪时也能切换；重复包不重复切换。
	if (FlightLoop_GetMode() != FLIGHT_MODE_STABILIZED) {
		printf("FAIL boot mode not Stabilized\n");
		return 1;
	}
	FlightLoop_OnRcPacket(0x1000, 0x1000, 0x1000, 0x1000, 0);
	FlightLoop_OnRcPacket(0x1000, 0x1000, 0x1000, 0x1000, 0x0004);
	if (FlightLoop_GetMode() != FLIGHT_MODE_ALTITUDE) {
		printf("FAIL K3 did not switch to Altitude\n");
		return 1;
	}
	FlightLoop_OnRcPacket(0x1000, 0x1000, 0x1000, 0x1000, 0x0004);
	if (FlightLoop_GetMode() != FLIGHT_MODE_ALTITUDE) {
		printf("FAIL duplicate K3 packet toggled again\n");
		return 1;
	}
	FlightLoop_OnRcPacket(0x1000, 0x1000, 0x1000, 0x1000, 0);
	FlightLoop_OnRcPacket(0x1000, 0x1000, 0x1000, 0x1000, 0x0004);
	if (FlightLoop_GetMode() != FLIGHT_MODE_STABILIZED) {
		printf("FAIL K3 did not switch back to Stabilized\n");
		return 1;
	}

	for (i = 0; i < 140; i++) {
		g_now += FLIGHT_PERIOD_TICKS;
		FlightLoop_Process();
		if (FlightLoop_StartupTestReady()) {
			ready = 1;
			break;
		}
	}
	if (!read_ok) {
		printf("FAIL sensor stub not called\n");
		return 1;
	}
	if (!ready) {
		printf("FAIL startup not ready i=%d n=%u ticks=%u lpf=%d/%d/%d\n",
			   i, FlightLoop_StartupTestStillN(), FlightLoop_StartupTestStillTicks(),
			   FlightLoop_StartupTestLpf(0), FlightLoop_StartupTestLpf(1),
			   FlightLoop_StartupTestLpf(2));
		return 1;
	}
	if (g_att_frames) {
		printf("FAIL ATT emitted before the first valid estimate\n");
		return 1;
	}
	if (g_mode_n < 3
		|| strcmp(g_mode_lines[0], "MODE,BOOT,Stabilized\n") != 0
		|| strcmp(g_mode_lines[1], "MODE,K3,Stabilized,Altitude\n") != 0
		|| strcmp(g_mode_lines[2], "MODE,K3,Altitude,Stabilized\n") != 0) {
		printf("FAIL MODE echo lines n=%d\n", g_mode_n);
		return 1;
	}
	uart_send_end = 0;
	for (int step = 0; step < 4; ++step) {
		g_now += FLIGHT_PERIOD_TICKS;
		FlightLoop_Process();
	}
	if (g_att_frames) {
		printf("FAIL ATT attempted a send while UART was busy\n");
		return 1;
	}
	uart_send_end = 1;
	g_now += FLIGHT_PERIOD_TICKS;
	FlightLoop_Process();              // 就绪后的第一个完整控制拍
	printf("PASS startup ready at sample %d\n", i);

	printf("PASS mode boot/K3 toggle/dedup, MODE echo\n");

	// UART 忙时切换只保留待发事件，空闲后补发一次。
	{
		int before = g_mode_n;

		uart_send_end = 0;
		FlightLoop_OnRcPacket(0x1000, 0x1000, 0x1000, 0x1000, 0);
		FlightLoop_OnRcPacket(0x1000, 0x1000, 0x1000, 0x1000, 0x0004);
		g_now += FLIGHT_PERIOD_TICKS;
		FlightLoop_Process();
		if (g_mode_n != before) {
			printf("FAIL MODE sent while UART busy\n");
			return 1;
		}
		uart_send_end = 1;
		g_now += FLIGHT_PERIOD_TICKS;
		FlightLoop_Process();
		if (g_mode_n != before + 1
			|| strcmp(g_mode_lines[before],
					  "MODE,K3,Stabilized,Altitude\n") != 0) {
			printf("FAIL MODE pending not resent\n");
			return 1;
		}
	}

	// 合法低油门包：FB=0x0400（-307）、其余中位、0002 解锁事件
	FlightLoop_OnRcPacket(0x1000, 0x1000, 0x0400, 0x1000, 0x0002);
	if (!FlightLoop_StartupTestArmed()) {
		printf("FAIL valid 0002 did not unlock after startup\n");
		return 1;
	}
	printf("PASS valid 0002 unlocks after startup\n");

	// 正式路径没有闭环控制器：中高油门和 K3 按键都不得驱动电机。
	// fb=0x1BFE 对应 +307 满油门；0x176C 对应约 +190 中高油门。
	FlightLoop_OnRcPacket(0x1000, 0x1000, 0x1BFE, 0x1000, 0x0004);
	g_now += FLIGHT_PERIOD_TICKS;
	FlightLoop_Process();
	if (!pwm_all_zero()) {
		printf("FAIL high throttle armed pwm nonzero\n");
		return 1;
	}
	FlightLoop_OnRcPacket(0x1000, 0x1000, 0x176C, 0x1000, 0x0004);
	g_now += FLIGHT_PERIOD_TICKS;
	FlightLoop_Process();
	if (!pwm_all_zero()) {
		printf("FAIL mid-high throttle + K3 pwm nonzero\n");
		return 1;
	}
	printf("PASS armed high/mid throttle + K3 keep pwm zero\n");

	// 回到低油门，后续仍检查 ATT 节奏。
	FlightLoop_OnRcPacket(0x1000, 0x1000, 0x0400, 0x1000, 0);
	for (int step = 0; step < 100; ++step) {
		g_now += FLIGHT_PERIOD_TICKS;
		FlightLoop_Process();
	}
	if (g_bad_att || g_att_frames < 5 || g_att_frames > 6) {
		printf("FAIL flight ATT frames=%u error=%d\n", g_att_frames, g_bad_att);
		return 1;
	}
	printf("PASS flight ATT frames=%u, estimator quaternion and UART busy\n", g_att_frames);
	if (!check_attitude_tick_wrap()) {
		printf("FAIL flight ATT tick wrap\n");
		return 1;
	}
	printf("PASS flight ATT tick wrap, 100 ms cadence\n");
	printf("RESULT OK\n");
	return 0;
}
