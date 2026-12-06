/*
 * 台架压力离线回放：实际 Baro64Est.c + K3Hold.c。
 *
 * 输入文本每行“板端 tick 压力 0.1Pa”，tick 为压力样本 tick；按 200 Hz
 * 控制拍推进，样本到达时喂给 Baro64Est，每个控制拍调用 K3Hold。
 * 两个变体由编译宏 C_K3_HOLD_HOVER_LEGACY_LIMIT 选择：
 *   0=当前去 ±40 限幅，1=旧 ±40 限幅。
 *
 * 控制拍固定使用 176 PWM 悬停基准、500 ms 切入和 0.1 s^-2 积分；
 * 垂速 P 由编译宏 C_K3_HOLD_VZ_P 指定。入口手动油门取 0（190 PWM），
 * 仅用于生成 0.5 秒过渡偏置；两组在同一个 lock tick 锁高。
 *
 * 输出 CSV：tick,rel_s,mode,hb_mm,h_mm,vz_mm_s,trim,req_thr,req_pwm,
 *            limit_flags
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightConfig.h"
#include "Baro64Est.h"
#include "K3Hold.h"
#include "MotorMixer.h"
#include "BaroMeasure.h"

/* 主机侧替代飞控 UART/时钟；回放不发送 B6/K6 帧。 */
volatile unsigned char uart_send_end = 1;

u8 UartTrySend(unsigned char *dat, unsigned char len)
{
	(void)dat;
	(void)len;
	return 1;
}

unsigned int clock_time(void)
{
	return 0;
}

typedef struct {
	u32 raw_tick;
	unsigned long long abs_tick;
	s32 pressure_01pa;
	u32 seq;
} ReplaySample;

int main(int argc, char **argv)
{
	FILE *fp;
	FILE *out;
	ReplaySample *samples;
	size_t cap = 4096;
	size_t n = 0;
	u32 first_raw;
	u32 lock_raw;
	unsigned long long first_abs;
	unsigned long long last_abs;
	unsigned long long lock_abs;
	unsigned long long now_abs;
	size_t si = 0;
	u32 prev_raw = 0;
	u8 first = 1;
	u8 key = 0;
	u8 locked = 0;
	K3Hold k3;

	if (argc != 4) {
		fprintf(stderr, "用法：%s <samples.txt> <lock_tick> <out.csv>\n",
				argv[0]);
		return 2;
	}

	fp = fopen(argv[1], "r");
	if (!fp) {
		fprintf(stderr, "无法打开输入：%s\n", argv[1]);
		return 2;
	}
	lock_raw = (u32)strtoul(argv[2], NULL, 0);
	samples = malloc(cap * sizeof(*samples));
	if (!samples) {
		fclose(fp);
		return 2;
	}

	while (1) {
		unsigned int tick;
		int pressure;

		if (fscanf(fp, "%u %d", &tick, &pressure) != 2) break;
		if (n == cap) {
			ReplaySample *p;

			cap *= 2;
			p = realloc(samples, cap * sizeof(*samples));
			if (!p) {
				free(samples);
				fclose(fp);
				return 2;
			}
			samples = p;
		}
		if (first) {
			samples[n].abs_tick = tick;
			first = 0;
		} else {
			samples[n].abs_tick = samples[n - 1].abs_tick
								  + (u32)(tick - prev_raw);
		}
		samples[n].raw_tick = tick;
		samples[n].pressure_01pa = pressure;
		samples[n].seq = (u32)n + 1u;
		prev_raw = tick;
		n++;
	}
	fclose(fp);
	if (!n) {
		fprintf(stderr, "输入没有样本\n");
		free(samples);
		return 2;
	}

	first_raw = samples[0].raw_tick;
	first_abs = samples[0].abs_tick;
	last_abs = samples[n - 1].abs_tick;
	/* 找锁高时刻：第一个 raw tick 到达/越过 lock 的样本。 */
	lock_abs = last_abs;
	for (size_t i = 0; i < n; i++) {
		if ((s32)(samples[i].raw_tick - lock_raw) >= 0) {
			lock_abs = samples[i].abs_tick;
			break;
		}
	}

	Baro64Est_Init(first_raw);
	K3Hold_Init(&k3);

	out = fopen(argv[3], "w");
	if (!out) {
		fprintf(stderr, "无法打开输出：%s\n", argv[3]);
		free(samples);
		return 2;
	}
	fprintf(out, "tick,rel_s,mode,hb_mm,h_mm,vz_mm_s,trim,req_thr,"
				 "req_pwm,limit_flags\n");

	now_abs = first_abs;
	while (now_abs <= last_abs + CLOCK_SYS_CLOCK_HZ) {
		u32 now_raw = first_raw + (u32)(now_abs - first_abs);
		s32 h_q16;
		s32 vz_q16;
		s32 hb_q16;
		u32 sample_tick;
		u8 baro_ok;
		s32 req;
		s32 req_pwm;

		while (si < n && samples[si].abs_tick <= now_abs) {
			BaroMeasureSample s;

			memset(&s, 0, sizeof(s));
			s.tick = samples[si].raw_tick;
			s.sequence = samples[si].seq;
			s.pressure_01pa = samples[si].pressure_01pa;
			Baro64Est_OnSample(now_raw, &s);
			si++;
		}

		baro_ok = Baro64Est_GetControl(now_raw, &h_q16, &vz_q16,
									   &sample_tick);
		(void)sample_tick;
		if (!locked && now_abs >= lock_abs) {
			key = 1;
			locked = 1;
		}
		req = K3Hold_Update(&k3, key, 1, 1, 1, baro_ok,
							h_q16, vz_q16, 0);
		key = 0;
		Baro64Est_GetQ16(&hb_q16, NULL, NULL);
		req_pwm = MotorMixer_Thrust(req);
		fprintf(out, "%u,%.3f,%u,%ld,%ld,%ld,%ld,%ld,%ld,%u\n",
				now_raw,
				(double)(now_abs - first_abs) / (double)CLOCK_SYS_CLOCK_HZ,
				k3.mode,
				(long)Baro64Est_Q16ToMM(hb_q16),
				(long)Baro64Est_Q16ToMM(h_q16),
				(long)Baro64Est_Q16ToMM(vz_q16),
				(long)k3.trim, (long)req, (long)req_pwm,
				K3Hold_GetLimitFlags(&k3));
		now_abs += FLIGHT_PERIOD_TICKS;
	}
	fclose(out);
	free(samples);
	return 0;
}
