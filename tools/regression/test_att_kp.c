/*
 * 姿态估计 Kp 定点回归。
 *
 * 姿态 P 增益单位 1/s；台架三组 Kp=2.0/6.0/10.0，在生成头中按
 * 1/65536 的整数计数（例如 2.0 -> 131072）。加速度输入单位 mg，
 * 1000 表示 1g；四元数 1.0 编码为 32768。
 *
 * 覆盖：
 *   1. 满可信度下正负横向误差的纠偏量按 1:3:5 增长；
 *   2. 10.0 不被 32 位溢出、截断或夹到 2.0；
 *   3. 三组回传四元数必须互不相同，防止增益串用。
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

/* 满可信度 1g 横向误差：ax=+1000 或 -1000 mg，只产生绕 Y 的纠偏。 */
static int run_case(att_i32 ax, int *c0, int *c1, int *c2)
{
	euler_q_t a0, a1, a2;
	att_i32 acc[3] = { ax, 0, 0 };
	att_i32 gyr[3] = { 0, 0, 0 };

	init_level(&a0);
	a1 = a0;
	a2 = a0;
	Euler_UpdateKp(&a0, acc, gyr, 100, 1000, FLIGHT_ATT_KP_BENCH_0_Q15);
	Euler_UpdateKp(&a1, acc, gyr, 100, 1000, FLIGHT_ATT_KP_BENCH_1_Q15);
	Euler_UpdateKp(&a2, acc, gyr, 100, 1000, FLIGHT_ATT_KP_BENCH_2_Q15);
	*c0 = a0.q[2];
	*c1 = a1.q[2];
	*c2 = a2.q[2];
	return 0;
}

static int check_ratios(att_i32 ax, int c0, int c1, int c2)
{
	if (ax > 0) {
		if (c0 <= 0) {
			printf("FAIL 正误差 Kp=2.0 未产生正值 c0=%d\n", c0);
			return 1;
		}
		if (c1 < 3 * c0 - 12 || c1 > 3 * c0 + 12) {
			printf("FAIL 正误差 Kp=6.0 c0=%d c1=%d\n", c0, c1);
			return 1;
		}
		if (c2 < 5 * c0 - 12 || c2 > 5 * c0 + 12) {
			printf("FAIL 正误差 Kp=10.0 c0=%d c2=%d\n", c0, c2);
			return 1;
		}
	} else {
		if (c0 >= 0) {
			printf("FAIL 负误差 Kp=2.0 未产生负值 c0=%d\n", c0);
			return 1;
		}
		if (c1 > 3 * c0 + 12 || c1 < 3 * c0 - 12) {
			printf("FAIL 负误差 Kp=6.0 c0=%d c1=%d\n", c0, c1);
			return 1;
		}
		if (c2 > 5 * c0 + 12 || c2 < 5 * c0 - 12) {
			printf("FAIL 负误差 Kp=10.0 c0=%d c2=%d\n", c0, c2);
			return 1;
		}
	}
	if (c0 == c1 || c1 == c2) {
		fail("Kp=2.0/6.0/10.0 输出重合");
	}
	return 0;
}

int main(void)
{
	int p0, p1, p2;
	int n0, n1, n2;

	if (FLIGHT_ATT_KP_BENCH_0_Q15 != 65536
		|| FLIGHT_ATT_KP_BENCH_1_Q15 != 196608
		|| FLIGHT_ATT_KP_BENCH_2_Q15 != 327680) {
		fail("台架 Kp 不是 2.0/6.0/10.0");
	}
	if (C_MAHONY_KP_Q15 != 16384) {
		fail("正式基线默认 Kp 不是 0.5");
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
		   "Kp0/1/2=%d/%d/%d\n",
		   p0, p1, p2, n0, n1, n2,
		   FLIGHT_ATT_KP_BENCH_0_Q15, FLIGHT_ATT_KP_BENCH_1_Q15,
		   FLIGHT_ATT_KP_BENCH_2_Q15);
	return 0;
}
