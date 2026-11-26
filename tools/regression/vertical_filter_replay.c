#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "VerticalFilter.h"

// 正常化输入：tick,kind,value_a_q16,value_b_q16,seq,valid
// 输出两只滤波器的 Q16 状态。
int main(int argc, char **argv)
{
	FILE *fp;
	char line[256];
	VerticalFilter a, b;
	long h0;
	long kh = 32768;
	long kv = 32768;
	const char *input;

	if (argc >= 5) {
		kh = strtol(argv[1], NULL, 0);
		kv = strtol(argv[2], NULL, 0);
		h0 = strtol(argv[3], NULL, 0);
		input = argv[4];
	} else if (argc >= 3) {
		h0 = strtol(argv[1], NULL, 0);
		input = argv[2];
	} else {
		fprintf(stderr, "usage: %s [kh_q16 kv_q16] h0_q16 input.csv\n", argv[0]);
		return 2;
	}
	fp = fopen(input, "r");
	if (!fp) return 2;
	VerticalFilter_InitGains(&a, (s32)h0, (s32)kh, (s32)kv);
	VerticalFilter_InitGains(&b, (s32)h0, (s32)kh, (s32)kv);
	printf("tick,kind,seq,hA_q16,vzA_q16,hB_q16,vzB_q16,validA,validB,gapA,gapB\n");
	while (fgets(line, sizeof(line), fp)) {
		char kind[8];
		unsigned long long tick;
		unsigned long seq;
		long va, vb, valid;
		char *p, *q;

		p = line;
		q = strchr(p, ',');
		if (!q) continue;
		*q = 0;
		tick = strtoull(p, NULL, 10);
		p = q + 1;
		q = strchr(p, ',');
		if (!q) continue;
		*q = 0;
		strncpy(kind, p, sizeof(kind) - 1);
		kind[sizeof(kind) - 1] = 0;
		p = q + 1;
		q = strchr(p, ',');
		if (!q) continue;
		*q = 0;
		va = strtol(p, NULL, 10);
		p = q + 1;
		q = strchr(p, ',');
		if (!q) continue;
		*q = 0;
		vb = strtol(p, NULL, 10);
		p = q + 1;
		q = strchr(p, ',');
		if (!q) continue;
		*q = 0;
		seq = strtoul(p, NULL, 10);
		valid = strtol(q + 1, NULL, 10);
		if (!valid) continue;
		if (strcmp(kind, "AZ") == 0) {
			VerticalFilter_Az(&a, (s32)va, (u32)tick);
			VerticalFilter_Az(&b, (s32)vb, (u32)tick);
		} else if (strcmp(kind, "HB") == 0) {
			VerticalFilter_Hb(&a, (s32)va, (u32)seq, (u32)tick);
			VerticalFilter_Hb(&b, (s32)va, (u32)seq, (u32)tick);
		} else {
			continue;
		}
		printf("%llu,%s,%lu,%ld,%ld,%ld,%ld,%u,%u,%u,%u\n",
			   tick, kind, seq,
			   (long)VerticalFilter_GetHq16(&a),
			   (long)VerticalFilter_GetVzQ16(&a),
			   (long)VerticalFilter_GetHq16(&b),
			   (long)VerticalFilter_GetVzQ16(&b),
			   a.valid, b.valid, a.gap, b.gap);
	}
	fclose(fp);
	return 0;
}
