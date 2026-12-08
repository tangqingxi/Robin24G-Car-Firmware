/*
 * 姿态估计 Kp 定点回归。
 *
 * 覆盖：
 *   1. Kp=0.5（16384）显式入口与正式 Euler_Update 逐位一致；
 *   2. 满可信度、正误差和负误差下，Kp=1.0/2.0 的纠偏量按 2/4 倍增长；
 *   3. Kp=2.0 的 65536 不被 32 位溢出、截断或夹到 1.0；
 *   4. 1.0 和 2.0 的回传四元数必须不同。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "UserEuler.h"
#include "FlightTuning.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static void init_level(euler_q_t *m)
{
	Euler_Reset(m);
	m->q[0] = ATT_Q15_ONE;
	m->q[1] = 0;
	m->q[2] = 0;
	m->q[3] = 0;
	m->ready = 1;
	m->have_prev = 0;
	m->t_ms = 0;
}

static int q_equal(const euler_q_t *a, const euler_q_t *b)
{
	int i;

	for (i = 0; i < 4; i++) {
		if (a->q[i] != b->q[i]) {
			return 0;
		}
	}
	return 1;
}

/* 满可信度 1g 横向误差：ax=+1000 或 -1000，只产生绕 Y 的纠偏。 */
static int run_case(att_i32 ax, int *c0, int *c1, int *c2)
{
	euler_q_t base, a0, a1, a2;
	att_i32 acc[3] = { ax, 0, 0 };
	att_i32 gyr[3] = { 0, 0, 0 };

	init_level(&base);
	a0 = base;
	a1 = base;
	a2 = base;
	Euler_Update(&base, acc, gyr, 100, 1000);
	Euler_UpdateKp(&a0, acc, gyr, 100, 1000, FLIGHT_ATT_KP_BENCH_0_Q15);
	Euler_UpdateKp(&a1, acc, gyr, 100, 1000, FLIGHT_ATT_KP_BENCH_1_Q15);
	Euler_UpdateKp(&a2, acc, gyr, 100, 1000, FLIGHT_ATT_KP_BENCH_2_Q15);
	if (!q_equal(&base, &a0)) {
		printf("FAIL 0.5 组与正式基线不一致 ax=%d base=%d/%d/%d/%d "
			   "a0=%d/%d/%d/%d\n",
			   ax, base.q[0], base.q[1], base.q[2], base.q[3],
			   a0.q[0], a0.q[1], a0.q[2], a0.q[3]);
		return 1;
	}
	*c0 = a0.q[2];
	*c1 = a1.q[2];
	*c2 = a2.q[2];
	return 0;
}

static int check_ratios(att_i32 ax, int c0, int c1, int c2)
{
	if (ax > 0) {
		if (c0 <= 0) {
			printf("FAIL 正误差 Kp=0.5 未产生正值 c0=%d\n", c0);
			return 1;
		}
		if (c1 < 2 * c0 - 2 || c1 > 2 * c0 + 2) {
			printf("FAIL 正误差 Kp=1.0 c0=%d c1=%d\n", c0, c1);
			return 1;
		}
		if (c2 < 4 * c0 - 4 || c2 > 4 * c0 + 4) {
			printf("FAIL 正误差 Kp=2.0 c0=%d c2=%d\n", c0, c2);
			return 1;
		}
	} else {
		if (c0 >= 0) {
			printf("FAIL 负误差 Kp=0.5 未产生负值 c0=%d\n", c0);
			return 1;
		}
		if (c1 > 2 * c0 + 2 || c1 < 2 * c0 - 2) {
			printf("FAIL 负误差 Kp=1.0 c0=%d c1=%d\n", c0, c1);
			return 1;
		}
		if (c2 > 4 * c0 + 4 || c2 < 4 * c0 - 4) {
			printf("FAIL 负误差 Kp=2.0 c0=%d c2=%d\n", c0, c2);
			return 1;
		}
	}
	if (c1 == c2) {
		fail("Kp=1.0 和 2.0 输出重合");
	}
	return 0;
}

int main(void)
{
	int p0, p1, p2;
	int n0, n1, n2;

	if (FLIGHT_ATT_KP_BENCH_0_Q15 != C_MAHONY_KP_Q15) {
		fail("Kp=0.5 组与正式基线增益不一致");
	}
	if (FLIGHT_ATT_KP_BENCH_2_Q15 != 65536) {
		fail("Kp=2.0 必须使用 65536，而不是 32768");
	}

	if (run_case(1000, &p0, &p1, &p2)) {
		return 1;
	}
	if (check_ratios(1000, p0, p1, p2)) {
		return 1;
	}
	if (run_case(-1000, &n0, &n1, &n2)) {
		return 1;
	}
	if (check_ratios(-1000, n0, n1, n2)) {
		return 1;
	}

	printf("PASS attitude Kp: +err q2=%d/%d/%d, -err q2=%d/%d/%d, "
		   "Kp2=%d\n",
		   p0, p1, p2, n0, n1, n2, FLIGHT_ATT_KP_BENCH_2_Q15);
	return 0;
}
