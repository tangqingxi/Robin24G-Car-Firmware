#include <stdio.h>
#include "AzDiag.h"

int main(void)
{
	s32 acc[3] = {10, -20, 1000};
	s32 q[4] = {32767, 0, 0, 0};
	u32 t = 0;

	AzDiag_Init();
	for (int i = 0; i < 10; i++) {
		AzDiag_Sample(t, 0, 0, 1, 0, 0, acc, q, 5, 3);
		t += 120000u;
	}
	if (!g_az_diag.seg[0].n) return 1;
	for (int i = 0; i < 10; i++) {
		AzDiag_Sample(t, 1, 0, 1, 100, 1, acc, q, 5, 3);
		t += 120000u;
	}
	if (!g_az_diag.seg[1].n) return 1;
	for (int i = 0; i < 10; i++) {
		AzDiag_Sample(t, 0, 1, 1, 0, 0, acc, q, 5, 3);
		t += 120000u;
	}
	if (!g_az_diag.seg[2].n) return 1;
	if (g_az_diag.seg[0].n != 10 || g_az_diag.seg[1].n != 10
		|| g_az_diag.seg[2].n != 10) return 1;
	if (g_az_diag.seg[0].sum[2] != 10000
		|| g_az_diag.seg[0].min[2] != 1000
		|| g_az_diag.seg[0].max[2] != 1000) return 1;
	printf("PASS az diag: locked/low/estop segments, sums/min/max\n");
	return 0;
}
