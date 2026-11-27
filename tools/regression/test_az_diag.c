#include <stdio.h>
#include "AzDiag.h"

int main(void)
{
	AzDiagSample s;
	u32 t = 0;

	AzDiag_Init();
	s.now = 0; s.raw_z_lsb = 10; s.pre_lpf_z_mg = 1000;
	s.post_lpf_z_mg = 1050; s.az_mm_s2 = 50; s.az_debias_mm_s2 = 20;
	s.pwm_min = 0; s.pwm_max = 0;
	s.armed = 0; s.estop_seen = 0; s.bias_ready = 1; s.valid = 1;
	for (int i = 0; i < 1200; i++) {
		s.now = t; AzDiag_Sample(&s); t += 240000u;
	}
	if (g_az_diag.seg[0].n == 0) return 1;
	{
		u32 n0 = g_az_diag.seg[1].n;
		s.valid = 0;
		s.now = t; AzDiag_Sample(&s);
		if (g_az_diag.seg[1].n != n0) return 1;
		s.valid = 1;
	}
	s.armed = 1; s.pwm_min = 95; s.pwm_max = 105;
	for (int i = 0; i < 1500; i++) {
		s.now = t; AzDiag_Sample(&s); t += 240000u;
	}
	if (g_az_diag.seg[1].n == 0) return 1;
	if (g_az_diag.seg[1].pwm_min != 95
		|| g_az_diag.seg[1].pwm_max != 105) return 1;
	s.armed = 0; s.estop_seen = 1; s.pwm_min = 0; s.pwm_max = 0;
	for (int i = 0; i < 1500; i++) {
		s.now = t; AzDiag_Sample(&s); t += 240000u;
	}
	if (g_az_diag.seg[2].n == 0) return 1;
	if (g_az_diag.seg[2].min[3] != 20
		|| g_az_diag.seg[2].max[3] != 20) return 1;
	printf("PASS az 4ch: actual PWM range, valid gate, estop segment\n");
	return 0;
}
