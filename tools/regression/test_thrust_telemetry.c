/*
 * 拆桨台架 FTB/FTA 遥测帧回归。
 * 覆盖字段存在、100 ms 触发、非阻塞发送、FTB/FTA 同拍锁存、
 * UART 忙时跨拍重试、上锁停机不计碰限和帧长不超过正式 UART 缓冲。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightConfig.h"
#include "ThrustTelemetry.h"
#include "MotorMixer.h"
#include "VerticalControl.h"

volatile unsigned char uart_send_end = 1;
static char g_ftb[400];
static char g_fta[256];
static unsigned g_ftb_len;
static unsigned g_fta_len;

u8 UartTrySend(u8 *d, u8 n)
{
	if (n > 3 && memcmp(d, "FTA,", 4) == 0) {
		if (n < sizeof(g_fta)) {
			memcpy(g_fta, d, n);
			g_fta[n] = 0;
			g_fta_len = n;
		}
	} else if (n < sizeof(g_ftb)) {
		memcpy(g_ftb, d, n);
		g_ftb[n] = 0;
		g_ftb_len = n;
	}
	return 1;
}

unsigned int clock_time(void) { return 0; }

static int fta_field(int idx)
{
	char buf[256];
	char *tok[32];
	int n = 0;
	char *p;

	strncpy(buf, g_fta, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	for (p = strtok(buf, ","); p && n < 32; p = strtok(NULL, ",")) {
		tok[n++] = p;
	}
	if (n <= idx) return 0x7FFFFFFF;
	return atoi(tok[idx]);
}

static void clear_frames(void)
{
	g_ftb_len = 0;
	g_fta_len = 0;
	g_ftb[0] = 0;
	g_fta[0] = 0;
}

int main(void)
{
	AttitudeControl ac;
	int cmd[4] = { 0, 100, 50, -30 };
	s32 tau[3] = { 1104, -1136, 1792 };
	s32 rate[3] = { 10, -20, 30 };
	u16 pwm[4] = { 199, 181, 190, 190 };
	u32 now;

	memset(&ac, 0, sizeof(ac));
	ac.tgt_att[0] = 977;
	ac.tgt_att[1] = -977;
	ac.yaw_deg100 = 4500;
	ac.tgt_yaw_rate = 1536;
	ac.tgt_rate[0] = 100;
	ac.tgt_rate[1] = -200;
	ac.tgt_rate[2] = 300;

	if (C_THRUST_TELEM_MS != 100) {
		printf("FAIL FTB period %d\n", C_THRUST_TELEM_MS);
		return 1;
	}

	/* 1. 正常周期：FTB 先发，FTA 下一拍用同一锁存数据。 */
	clear_frames();
	uart_send_end = 1;
	ThrustTelemetry_Init(1000);
	now = 1000 + FLIGHT_PERIOD_TICKS * 20u;
	ThrustTelemetry_Service(now, 1, 1, cmd, MOTOR_HOVER_THRUST_Q16,
							&ac, tau, rate, pwm, 1, 3,
							VERTICAL_EVENT_ENTRY,
							MOTOR_HOVER_THRUST_Q16,
							MOTOR_HOVER_THRUST_Q16);
	if (!g_ftb_len || g_ftb_len >= 200 || g_fta_len != 0) {
		printf("FAIL FTB first len=%u fta=%u\n", g_ftb_len, g_fta_len);
		return 1;
	}
	if (strncmp(g_ftb, "FTB,", 4) != 0
		|| !strstr(g_ftb, ",27058,") || !strstr(g_ftb, ",199,")) {
		printf("FAIL FTB fields: %s", g_ftb);
		return 1;
	}
	// K3 事件：event=1，前一拍/首拍均为 0.41 N。
	if (!strstr(g_ftb, ",1,41,41,")) {
		printf("FAIL FTB K3 event fields: %s", g_ftb);
		return 1;
	}
	ThrustTelemetry_Service(now + FLIGHT_PERIOD_TICKS, 1, 1, cmd,
							MOTOR_HOVER_THRUST_Q16, &ac, tau, rate,
							pwm, 1, 3, 0, 0, 0);
	if (!g_fta_len || g_fta_len >= 200 || strncmp(g_fta, "FTA,", 4) != 0) {
		printf("FAIL FTA frame len=%u: %s\n", g_fta_len, g_fta);
		return 1;
	}
	if (fta_field(3) != 1 || fta_field(4) != MOTOR_HOVER_THRUST_Q16
		|| fta_field(7) != 1104 || fta_field(16) != 0
		|| fta_field(17) != 0 || fta_field(19) <= 0) {
		printf("FAIL FTA fields: %s\n", g_fta);
		return 1;
	}

	/* 2. UART 忙：周期到时不锁存；空闲后整对锁存，FTA 跨拍仍用同拍数据。
	 * 上锁停机（armed=0、四路 0、请求 T=mg）不得记为碰限。 */
	clear_frames();
	uart_send_end = 1;
	ThrustTelemetry_Init(5000);
	now = 5000 + FLIGHT_PERIOD_TICKS * 20u;
	uart_send_end = 0;
	ThrustTelemetry_Service(now, 1, 0, cmd, 30000, &ac, tau, rate,
							pwm, 0, 0, 0, 0, 0);
	if (g_ftb_len || g_fta_len) {
		printf("FAIL busy period latched early\n");
		return 1;
	}
	{
		s32 tau_b[3] = { 3328, -3328, 4448 };
		u16 pwm_zero[4] = { 0, 0, 0, 0 };
		u32 latch = now + FLIGHT_PERIOD_TICKS;
		char hexbuf[16];

		uart_send_end = 1;
		ThrustTelemetry_Service(latch, 1, 0, cmd, 40000, &ac, tau_b,
								rate, pwm_zero, 0, 0, 0, 0, 0);
		snprintf(hexbuf, sizeof(hexbuf), "%08X", latch);
		if (!g_ftb_len || !strstr(g_ftb, hexbuf)
			|| !strstr(g_ftb, ",40000,")) {
			printf("FAIL cross-tick FTB: %s", g_ftb);
			return 1;
		}
		// 模拟 FTB 占用 UART，FTA 必须等下一拍。
		uart_send_end = 0;
		ThrustTelemetry_Service(latch + FLIGHT_PERIOD_TICKS, 1, 0, cmd,
								50000, &ac, tau_b, rate, pwm, 0, 0,
								0, 0, 0);
		if (g_fta_len) {
			printf("FAIL FTA sent while UART busy\n");
			return 1;
		}
		uart_send_end = 1;
		ThrustTelemetry_Service(latch + 2 * FLIGHT_PERIOD_TICKS, 1, 0,
								cmd, 50000, &ac, tau_b, rate, pwm, 0,
								0, 0, 0, 0);
		if (!g_fta_len || !strstr(g_fta, hexbuf)
			|| !strstr(g_fta, ",40000,")
			|| !strstr(g_fta, ",3328,")) {
			printf("FAIL cross-tick FTA: %s\n", g_fta);
			return 1;
		}
		if (fta_field(3) != 0 || fta_field(16) != 0
			|| fta_field(17) != 0) {
			printf("FAIL locked stop counted as saturation: %s\n",
				   g_fta);
			return 1;
		}
	}

	printf("PASS thrust telemetry: FTB %u B, FTA %u B, 100 ms, "
		   "same-tick latch, busy retry, locked stop not saturated\n",
		   g_ftb_len, g_fta_len);
	return 0;
}
