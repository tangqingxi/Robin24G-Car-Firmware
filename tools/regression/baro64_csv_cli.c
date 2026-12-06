/*
 * 把板测 CSV 抽出的 (压力 tick, 温补压力) 逐条喂给实际 Baro64Est.c。
 * 同时输出 B6 帧（保持固件格式）和每条样本的 S 行，供
 * replay_baro64_csv.py 做连续估计值分析。主机侧使用。
 */
#include <stdio.h>
#include <string.h>

#include "Baro64Est.h"
#include "FlightConfig.h"

volatile unsigned char uart_send_end = 1;
static u32 g_now;

unsigned int clock_time(void) { return g_now; }

unsigned char UartTrySend(unsigned char *dat, unsigned char len)
{
	if (len >= 2 && dat[0] == 'B' && dat[1] == '6') {
		fwrite(dat, 1, len, stdout);
	}
	return 1;
}

int main(void)
{
	unsigned long tick;
	long pressure;
	unsigned long seq = 0;
	u16 pwm[4] = {0, 0, 0, 0};

	Baro64Est_Init(0);
	while (scanf("%lu %ld", &tick, &pressure) == 2) {
		BaroMeasureSample s;

		memset(&s, 0, sizeof(s));
		s.pressure_01pa = (s32)pressure;
		s.tick = (u32)tick;
		s.sequence = (u32)++seq;
		g_now = (u32)tick;
		Baro64Est_OnSample(g_now, &s);
		{
			s32 h_q16, vz_q16;
			u32 sample_tick;
			u8 ok = Baro64Est_GetControl(g_now, &h_q16, &vz_q16,
										&sample_tick);

			// S 行记录每条输入样本后的连续估计值，Q16 米/米每秒。
			printf("S,%lu,%ld,%ld,%u\n", tick, (long)h_q16,
				   (long)vz_q16, (unsigned)ok);
		}
		Baro64Est_Service(g_now, pwm);
	}
	return 0;
}
