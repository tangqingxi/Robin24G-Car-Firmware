#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "BaroAltitude.h"
#include "FlightConfig.h"

// 读取 v5 导出 CSV，按记录时间喂给实际 BaroAltitude。
int main(int argc, char **argv)
{
	FILE *fp;
	char line[256];
	BaroAltitude alt;
	u32 seq = 0;
	int header = 1;

	if (argc < 2) {
		fprintf(stderr, "usage: %s baro.csv\n", argv[0]);
		return 2;
	}
	fp = fopen(argv[1], "r");
	if (!fp) {
		perror(argv[1]);
		return 2;
	}
	BaroAltitude_Init(&alt);
	printf("session_ms,hb_mm,valid,zero_ready\n");
	while (fgets(line, sizeof(line), fp)) {
		char *p, *end;
		long ms, pressure;
		BaroMeasureSample s;

		if (header) {
			header = 0;
			continue;
		}
		p = strchr(line, ',');
		if (!p) continue;
		*p = 0;
		ms = strtol(line, &end, 10);
		if (*end) continue;
		p++;
		p = strchr(p, ',');
		if (!p) continue;
		p++;
		p = strchr(p, ',');
		if (!p) continue;
		p++;
		if (*p == '\r' || *p == '\n' || *p == 0) continue;
		pressure = strtol(p, &end, 10);
		if (end == p || *end == ',' || *end == '\r' || *end == '\n' || *end == 0) {
			if (end == p) continue;
		}
		s.pressure_01pa = (s32)pressure;
		s.tick = (u32)(ms * 24000);
		s.sequence = ++seq;
		BaroAltitude_Update(&alt, &s, s.tick, 1);
		printf("%ld,%ld,%u,%u\n", ms, (long)alt.hb_mm,
			   alt.valid, alt.zero_ready);
	}
	fclose(fp);
	return 0;
}
