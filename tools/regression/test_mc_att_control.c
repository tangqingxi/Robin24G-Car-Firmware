#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "McAttControl.h"
#include "McControlTuning.h"

int main(void)
{
	AttitudeThrustSetpointOutput sp = {0};
	McAttControlOutput out;
	s32 angle[3] = {0};
	int e, i;
	const int kp[] = {MC_ATT_KP_ROLL_Q16, MC_ATT_KP_PITCH_Q16, MC_ATT_KP_YAW_Q16};
	sp.valid = 1;
	for (e = -18000; e <= 18000; e += 5) {
		for (i = 0; i < 3; i++) sp.angle_deg100[i] = e;
		McAttControl_Update(angle, 1, &sp, &out);
		assert(out.valid);
		for (i = 0; i < 3; i++) {
			double ref = e * 3.141592653589793 / 18000 * kp[i] / 64;
			assert(fabs(out.omega_d_q10[i] - ref) < 2);
		}
	}
	angle[2] = 17900;
	sp.angle_deg100[2] = -17900;
	McAttControl_Update(angle, 1, &sp, &out);
	assert(out.valid && out.omega_d_q10[2] > 0 && out.omega_d_q10[2] < 200);
	sp.yaw_rate_ff_q10 = -1024;
	McAttControl_Update(angle, 1, &sp, &out);
	assert(out.omega_d_q10[2] == -1024);
	McAttControl_Update(angle, 0, &sp, &out);
	assert(!out.valid && !out.omega_d_q10[2]);
	sp.valid = 0;
	McAttControl_Update(angle, 1, &sp, &out);
	assert(!out.valid);
	puts("PASS Euler P: sweep, wrap, yaw feedforward, invalid");
	return 0;
}
