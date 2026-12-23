#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "AttitudeThrustSetpoint.h"
#include "model.h"

int main(void)
{
	ManualSetpointOutput m = {0};
	AltitudeMcPosControlOutput a = {0};
	AttitudeThrustSetpointOutput out;
	euler_q_t att = {0};
	int i;
	m.valid = m.attitude_valid = 1;
	m.roll_deg100 = 2500;
	m.pitch_deg100 = -1000;
	m.T_d_q16 = 12345;
	AttitudeThrustSetpoint_Update(0, &m, NULL, NULL, &out);
	assert(out.valid && out.T_d_q16 == 12345 && out.angle_deg100[1] == -1000);
	m.mode = FLIGHT_MODE_ALTITUDE;
	att.ready = 1;
	AttitudeThrustSetpoint_Update(1, &m, &a, &att, &out);
	assert(!out.valid && !out.T_d_q16);
	a.valid = 1;
	for (i = 0; i <= 90; i++) {
		double rad = i * 3.141592653589793 / 180;
		double proj = fmax(0.5, cos(rad));
		double ref;
		att.q[0] = lround(cos(rad/2)*32768);
		att.q[1] = lround(sin(rad/2)*32768);
		a.a_altz_d_q16 = (i % 3 - 1) * 65536;
		AttitudeThrustSetpoint_Update(1, &m, &a, &att, &out);
		ref = (MODEL_GRAVITY_Q16 - a.a_altz_d_q16) * (MODEL_MASS_MG/1e6) / proj;
		assert(out.valid && fabs(out.T_d_q16 - ref) < 0.0003 * ref + 2);
		assert(out.angle_deg100[0] == 2500 && out.angle_deg100[1] == -1000);
	}
	a.a_altz_d_q16 = MODEL_GRAVITY_Q16;
	AttitudeThrustSetpoint_Update(1, &m, &a, &att, &out);
	assert(!out.valid && !out.T_d_q16);
	puts("PASS thrust: manual, vertical sign, tilt, invalid");
	return 0;
}
