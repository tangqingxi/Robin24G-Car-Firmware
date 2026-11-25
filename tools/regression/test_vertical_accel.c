#include <stdio.h>
#include <math.h>
#include "VerticalAccel.h"

static euler_q_t q_from(float roll, float pitch)
{
	euler_q_t q;
	float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
	float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);

	q.q[0] = (s32)(cr * cp * 32768.0f);
	q.q[1] = (s32)(sr * cp * 32768.0f);
	q.q[2] = (s32)(cr * sp * 32768.0f);
	q.q[3] = (s32)(-sr * sp * 32768.0f);
	return q;
}

static void body_acc_at_rest(const euler_q_t *q, s32 acc[3])
{
	float q0 = q->q[0] / 32768.0f, q1 = q->q[1] / 32768.0f;
	float q2 = q->q[2] / 32768.0f, q3 = q->q[3] / 32768.0f;
	float r20 = 2.0f * (q1 * q3 - q0 * q2);
	float r21 = 2.0f * (q2 * q3 + q0 * q1);
	float r22 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);

	// 静止时加速度计指向机体上方，即 -down_body。
	acc[0] = (s32)(-1000.0f * r20);
	acc[1] = (s32)(-1000.0f * r21);
	acc[2] = (s32)(-1000.0f * r22);
}

static int abs_i(s32 v) { return v < 0 ? -v : v; }

int main(void)
{
	VerticalAccel a;
	euler_q_t q;
	s32 acc[3];
	int fail = 0;
	float angles[][2] = { {0, 0}, {0.5236f, 0}, {0, 0.4363f}, {0.4f, -0.35f} };
	int i;

	VerticalAccel_Init(&a);
	for (i = 0; i < 4; i++) {
		q = q_from(angles[i][0], angles[i][1]);
		body_acc_at_rest(&q, acc);
		if (!VerticalAccel_Update(&a, &q, acc, 1000u + i, i, 1, 1)
			|| abs_i(a.az_mm_s2) > 50) {
			printf("FAIL static %d az=%ld acc=%ld,%ld,%ld\n", i,
				   (long)a.az_mm_s2, (long)acc[0], (long)acc[1], (long)acc[2]);
			fail = 1;
		}
	}
	q = q_from(0, 0);
	acc[0] = 0; acc[1] = 0; acc[2] = -1100;
	VerticalAccel_Update(&a, &q, acc, 2000, 10, 1, 1);
	if (a.az_mm_s2 > -900) { puts("FAIL up sign"); fail = 1; }
	acc[2] = -900;
	VerticalAccel_Update(&a, &q, acc, 3000, 11, 1, 1);
	if (a.az_mm_s2 < 900) { puts("FAIL down sign"); fail = 1; }
	if (VerticalAccel_Update(&a, &q, acc, 3000, 12, 1, 1)
		|| a.valid) { puts("FAIL duplicate tick"); fail = 1; }
	if (VerticalAccel_Update(&a, &q, acc, 4000, 13, 0, 1)
		|| a.valid) { puts("FAIL attitude not ready"); fail = 1; }
	if (VerticalAccel_Update(&a, &q, acc, 5000, 14, 1, 0)
		|| a.valid) { puts("FAIL imu invalid"); fail = 1; }
	puts(fail ? "FAIL vertical accel" : "PASS vertical accel: tilt, signs, readiness, duplicate");
	return fail ? 1 : 0;
}
