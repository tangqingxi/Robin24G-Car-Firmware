#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "AltHold.h"

// 输入：tick,key,armed,att,alt_valid,h_q16,vz_q16,manual
// 输出逐拍 AltHold_Update 的真实状态。
int main(int argc, char **argv)
{
	FILE *fp;
	char line[256];
	AltHold a;

	if (argc < 2) return 2;
	fp = fopen(argv[1], "r");
	if (!fp) return 2;
	AltHold_Init(&a);
	printf("tick,key,armed,att,alt,out,mode,trim,base,h,vz,exit,reject\n");
	while (fgets(line, sizeof(line), fp)) {
		char *p = line, *q;
		long v[8];
		int i;
		for (i = 0; i < 8; i++) {
			q = strchr(p, ',');
			if (q) *q = 0;
			v[i] = strtol(p, NULL, 10);
			if (!q) break;
			p = q + 1;
		}
		if (i < 7) continue;
		{
			s32 out = AltHold_Update(&a, (u8)v[1], (u8)v[2], (u8)v[3],
									 (u8)v[4], (s32)v[5], (s32)v[6],
									 (s32)v[7]);
			printf("%ld,%ld,%ld,%ld,%ld,%ld,%u,%ld,%ld,%ld,%ld,%u,%u\n",
				   v[0], v[1], v[2], v[3], v[4], (long)out, a.mode,
				   (long)a.trim, (long)a.base_throttle,
				   (long)a.last_h_q16, (long)a.last_vz_q16,
				   a.exit_reason, a.reject_reason);
		}
	}
	fclose(fp);
	return 0;
}
