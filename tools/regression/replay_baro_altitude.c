#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "BaroAltitude.h"
#include "FlightConfig.h"

// 读取 v5 原始记录；时间轴按记录头 start_ms + session_ms 生成。
static u16 rd16(const unsigned char *p)
{
	return (u16)(p[0] | ((u16)p[1] << 8));
}

static s16 rds16(const unsigned char *p)
{
	return (s16)rd16(p);
}

static u32 rd32(const unsigned char *p)
{
	return (u32)p[0] | ((u32)p[1] << 8)
		| ((u32)p[2] << 16) | ((u32)p[3] << 24);
}

int main(int argc, char **argv)
{
	FILE *fp;
	unsigned char data[4096];
	size_t n;
	u32 start_ms;
	s32 f_base;
	BaroAltitude alt;
	u32 seq = 0;
	unsigned int slot;

	if (argc < 2) {
		fprintf(stderr, "usage: %s LPC2623.bin\n", argv[0]);
		return 2;
	}
	fp = fopen(argv[1], "rb");
	if (!fp) {
		perror(argv[1]);
		return 2;
	}
	n = fread(data, 1, sizeof(data), fp);
	fclose(fp);
	if (n != 4096 || memcmp(data, "BARO", 4) != 0 || data[4] != 5
		|| rd16(data + 24) != 90 || rd16(data + 26) != 1000
		|| rd16(data + 46) != 180) {
		fprintf(stderr, "invalid v5 record\n");
		return 2;
	}
	start_ms = rd32(data + 8);
	f_base = (s32)rd32(data + 42);
	printf("start_ms=%u\n", start_ms);
	printf("boot_ms,session_ms,hb_mm,valid,zero_ready\n");

	BaroAltitude_Init(&alt);
	for (slot = 0; slot < 90; slot++) {
		BaroMeasureSample s;
		u32 session_ms = slot * 1000u;
		u32 boot_ms = start_ms + session_ms;
		u8 present = (data[620 + slot / 8] >> (slot % 8)) & 1u;

		if (!present) {
			// 缺样保留为空档，不插入伪样本。
			continue;
		}
		s.pressure_01pa = f_base + rds16(data + 416 + slot * 2);
		s.tick = boot_ms * 24000u;
		s.sequence = ++seq;
		BaroAltitude_Update(&alt, &s, s.tick, 1);
		printf("%u,%u,%ld,%u,%u\n", boot_ms, session_ms,
			   (long)alt.hb_mm, alt.valid, alt.zero_ready);
	}
	return 0;
}
