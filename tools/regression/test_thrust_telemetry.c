/*
 * 拆桨台架 FTB 遥测帧回归。
 * 覆盖字段存在、10 Hz 触发、非阻塞发送和帧长不超过正式 UART 缓冲。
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

int main(void)
{
	AttitudeControl ac;
	int cmd[4] = { 0, 100, 50, -30 };
	s32 tau[3] = { 1110, -1134, 1786 };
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
	ThrustTelemetry_Init(1000);
	now = 1000 + FLIGHT_PERIOD_TICKS * 20u;
	ThrustTelemetry_Service(now, 1, 1, cmd, MOTOR_HOVER_THRUST_Q16,
							&ac, tau, rate, pwm, 1, 3,
							VERTICAL_EVENT_ENTRY,
							MOTOR_HOVER_THRUST_Q16,
							MOTOR_HOVER_THRUST_Q16);
	if (!g_ftb_len || g_ftb_len >= 224) {
		printf("FAIL FTB length=%u\n", g_ftb_len);
		return 1;
	}
	if (strncmp(g_ftb, "FTB,", 4) != 0) {
		printf("FAIL FTB prefix: %s", g_ftb);
		putchar(10);
		return 1;
	}
	if (!strstr(g_ftb, ",27058,") || !strstr(g_ftb, ",199,")
		|| !strstr(g_ftb, ",181,") || !strstr(g_ftb, ",181,")) {
		printf("FAIL FTB fields: %s\n", g_ftb);
		return 1;
	}
	// K3 事件：event=1，前一拍/首拍均为 0.41 N（Q16→0.01 N 取整）。
	if (!strstr(g_ftb, ",1,41,41,")) {
		printf("FAIL FTB K3 event fields: %s\n", g_ftb);
		return 1;
	}
	// 至少包含 mode/armed/4 杆量/T/4 目标/3 目标速率/3 实测/3 力矩/
	// 4 PWM/4 估算/3 统计/4 K3 事件。
	{
		int commas = 0;
		char *p;

		for (p = g_ftb; *p; p++) if (*p == ',') commas++;
		if (commas < 38) {
			printf("FAIL FTB fields count=%d\n", commas);
			return 1;
		}
	}
	if (!g_fta_len || g_fta_len >= 224 || strncmp(g_fta, "FTA,", 4) != 0) {
		printf("FAIL FTA frame len=%u: %s\n", g_fta_len, g_fta);
		return 1;
	}
	if (!strstr(g_fta, ",27058,") || !strstr(g_fta, ",1110,")) {
		printf("FAIL FTA fields: %s\n", g_fta);
		return 1;
	}

	printf("PASS thrust telemetry: FTB %u B, FTA %u B, 100 ms, "
		   "K3 event/allocation fields present\n", g_ftb_len, g_fta_len);
	return 0;
}
