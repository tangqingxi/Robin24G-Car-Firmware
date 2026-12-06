/*
 * 64 Hz 气压计电机诊断 PM/MK 帧主机回归。
 *
 * 验证：PM 字段顺序、0.1 Pa 压力原值、sample_tick/ctrl_tick/age_us
 * 对齐、FlightSafety 后 PWM 透传、串口忙重试、丢样本计数、K3 标记帧。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "BaroMotorDiag.h"
#include "FlightTuning.h"

static char g_frame[160];
static int g_len;
static int g_ok = 1;

/* 测试侧替代真实 UART：g_ok=0 模拟上一帧仍在发送。 */
u8 UartTrySend(unsigned char *dat, unsigned char len)
{
	if (!g_ok) return 0;
	if (len >= sizeof(g_frame)) return 0;
	memcpy(g_frame, dat, len);
	g_frame[len] = 0;
	g_len = len;
	return 1;
}

static int split(char *buf, char *tok[], int max)
{
	int n = 0;
	char *p = strtok(buf, ",");

	while (p && n < max) {
		tok[n++] = p;
		p = strtok(NULL, ",");
	}
	return n;
}

static int check_pm(const char *what, unsigned long sample_tick,
					unsigned long seq, long pressure, unsigned long ctrl_tick,
					int p0, int p1, int p2, int p3,
					int hb, int h, int vz, unsigned long age,
					unsigned long drop, unsigned long flags)
{
	char buf[160];
	char *tok[20];
	int n;

	if (!g_len) return 0;
	strncpy(buf, g_frame, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	n = split(buf, tok, 20);
	if (n != 15 || strcmp(tok[0], "PM")) {
		printf("FAIL %s: fields=%d frame=%s\n", what, n, g_frame);
		return 0;
	}
	if (strtoul(tok[1], NULL, 16) != sample_tick
		|| strtoul(tok[2], NULL, 10) != seq
		|| strtol(tok[3], NULL, 10) != pressure
		|| strtoul(tok[4], NULL, 16) != ctrl_tick
		|| atoi(tok[5]) != p0 || atoi(tok[6]) != p1
		|| atoi(tok[7]) != p2 || atoi(tok[8]) != p3
		|| atoi(tok[9]) != hb || atoi(tok[10]) != h
		|| atoi(tok[11]) != vz
		|| strtoul(tok[12], NULL, 10) != age
		|| strtoul(tok[13], NULL, 10) != drop
		|| strtoul(tok[14], NULL, 10) != flags) {
		printf("FAIL %s: frame=%s\n", what, g_frame);
		return 0;
	}
	return 1;
}

static int check_mk(unsigned long tick, unsigned long seq)
{
	char buf[160];
	char *tok[5];
	int n;

	if (!g_len) return 0;
	strncpy(buf, g_frame, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = 0;
	n = split(buf, tok, 5);
	if (n != 3 || strcmp(tok[0], "MK")
		|| strtoul(tok[1], NULL, 16) != tick
		|| strtoul(tok[2], NULL, 10) != seq) {
		printf("FAIL marker: frame=%s\n", g_frame);
		return 0;
	}
	return 1;
}

int main(void)
{
	u16 pwm[4] = {120, 121, 122, 123};

	BaroMotorDiag_Init();

	/* 同拍发送：sample=0x1000，ctrl=0x1180，384 tick = 16 us。 */
	BaroMotorDiag_OnSample(0x1000, 7, 1013250, 850, 800, 100, 3);
	BaroMotorDiag_Service(0x1180, pwm, 1);
	if (!check_pm("same-tick", 0x1000, 7, 1013250, 0x1180,
				  120, 121, 122, 123, 850, 800, 100, 16, 0, 0x13))
		return 1;
	printf("PM len=%d frame=%s", g_len, g_frame);

	/* 串口忙：保留到下一控制拍，ctrl_tick/age_us 记录实际对齐。 */
	g_ok = 0;
	g_len = 0;
	BaroMotorDiag_OnSample(0x2000, 8, 1013260, 860, 810, 110, 3);
	BaroMotorDiag_Service(0x2100, pwm, 0);
	if (g_len != 0) {
		printf("FAIL retry: frame should not be sent while busy\n");
		return 1;
	}
	g_ok = 1;
	BaroMotorDiag_Service(0x2200, pwm, 0);
	/* 0x2200 - 0x2000 = 512 tick，/24 = 21 us；未解锁，flags 低 4 位。 */
	if (!check_pm("retry", 0x2000, 8, 1013260, 0x2200,
				  120, 121, 122, 123, 860, 810, 110, 21, 0, 3))
		return 1;

	/* 新样本在旧帧发出前到来：旧样本计丢帧，新帧带 drop=1。 */
	g_ok = 0;
	BaroMotorDiag_OnSample(0x3000, 9, 1013270, 870, 820, 120, 3);
	BaroMotorDiag_Service(0x3100, pwm, 1);
	BaroMotorDiag_OnSample(0x3200, 10, 1013280, 880, 830, 130, 3);
	g_ok = 1;
	BaroMotorDiag_Service(0x3300, pwm, 1);
	if (!check_pm("drop", 0x3200, 10, 1013280, 0x3300,
				  120, 121, 122, 123, 880, 830, 130, 10, 1, 0x13))
		return 1;

	/* K3 短按标记帧不携带压力/PWM，只给板端 tick。 */
	BaroMotorDiag_OnKey(0x4000);
	BaroMotorDiag_Service(0x4100, pwm, 1);
	if (!check_mk(0x4000, 1)) return 1;
	printf("MK %s", g_frame);

	/* 没有待发 PM 时 Service 不应发送。 */
	g_len = 0;
	BaroMotorDiag_Service(0x5000, pwm, 1);
	if (g_len != 0) {
		printf("FAIL idle service sent a frame\n");
		return 1;
	}

	printf("PASS baro motor diag: PM fields, 0.1 Pa, PWM align, "
		   "retry, drop, MK marker\n");
	return 0;
}
