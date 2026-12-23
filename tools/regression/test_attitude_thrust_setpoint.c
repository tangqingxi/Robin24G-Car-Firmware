/*
 * AttitudeThrustSetpoint 回归（主机侧）。
 *
 * 用 double 参考实现独立计算耦合范数、航向构造和四元数，再与定点输出比较。
 * 覆盖：Stabilized 原样复制、悬停、垂向正负加速度、北/东加速度倾转、
 * 非零航向与水平/垂向组合、极小非零范数、零范数、退化航向、输入失效、
 * 模式切换，以及 q_d 机体 -Z 轴和机头水平投影检查。
 *
 * 主机整数与物理量换算（只在本文件使用）：
 *   - 加速度 a_N/a_E/a_D：1 m/s² 编码为 65536，正值按 NED 方向
 *     （北/东/下）为正；例如 a_D=-65536 表示向下 -1 m/s²，即向上加速。
 *   - 目标推力 T_d：1 N 编码为 65536；例如悬停约 0.413 N。
 *   - 四元数 q_d：1.0 编码为 32768，例如 (32768,0,0,0) 为单位姿态。
 *   - 航向 yaw_deg100：0.01° 计数，30.00° -> 3000。
 *   - 偏航角速度：1/1024 rad/s 计数，1 rad/s -> 1024。
 * 正式固件路径不使用浮点；本文件的 double 只存在于主机测试。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "AttitudeThrustSetpoint.h"
#include "FlightConfig.h"
#include "model.h"

#define TEST_PI 3.14159265358979323846
#define TEST_ONE_Q15 32768.0
#define TEST_ONE_Q16 65536.0

static s32 cur_an, cur_ae, cur_ad, cur_yaw;
static int cur_set;
static int max_t_err;
static double max_axis_err;
static double max_heading_err;
static double max_qdot_err;

static int fail(const char *what)
{
	if (cur_set) {
		printf("case a_N=%d a_E=%d a_D=%d yaw=%d\n",
			   cur_an, cur_ae, cur_ad, cur_yaw);
	}
	printf("FAIL %s\n", what);
	exit(1);
}

static double deg2rad(double d)
{
	return d * TEST_PI / 180.0;
}

/* 主机参考：由 a_d 和航向解出推力方向、大小与四元数。 */
typedef struct {
	double T_q16;
	double q[4];
	double b1[3];
	double b2[3];
	double b3[3];
} Ref;

static int solve_ref(double an, double ae, double ad, double yaw_deg, Ref *r)
{
	const double g = MODEL_GRAVITY_Q16 / TEST_ONE_Q16;
	const double m = MODEL_MASS_MG / 1.0e6;
	double u[3], n, y[3], c[3], cn, yaw, q0, q1, q2, q3;
	double tr, s;

	u[0] = -an;
	u[1] = -ae;
	u[2] = g - ad;
	n = sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
	if (n <= 0.0) return 0;
	for (int i = 0; i < 3; i++) r->b3[i] = u[i] / n;
	yaw = deg2rad(yaw_deg);
	y[0] = -sin(yaw);
	y[1] = cos(yaw);
	y[2] = 0.0;
	c[0] = y[1] * r->b3[2] - y[2] * r->b3[1];
	c[1] = y[2] * r->b3[0] - y[0] * r->b3[2];
	c[2] = y[0] * r->b3[1] - y[1] * r->b3[0];
	cn = sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
	if (cn <= 0.0) return 0;
	for (int i = 0; i < 3; i++) r->b1[i] = c[i] / cn;
	// b3_D<0 时叉积水平投影反向；翻转 b1 使机头仍指期望航向。
	if (r->b3[2] < 0.0) {
		for (int i = 0; i < 3; i++) r->b1[i] = -r->b1[i];
	}
	r->b2[0] = r->b3[1] * r->b1[2] - r->b3[2] * r->b1[1];
	r->b2[1] = r->b3[2] * r->b1[0] - r->b3[0] * r->b1[2];
	r->b2[2] = r->b3[0] * r->b1[1] - r->b3[1] * r->b1[0];
	r->T_q16 = m * n * TEST_ONE_Q16;

	tr = r->b1[0] + r->b2[1] + r->b3[2];
	if (tr > 0.0) {
		s = sqrt(tr + 1.0) * 2.0;
		q0 = 0.25 * s;
		q1 = (r->b2[2] - r->b3[1]) / s;
		q2 = (r->b3[0] - r->b1[2]) / s;
		q3 = (r->b1[1] - r->b2[0]) / s;
	} else if (r->b1[0] > r->b2[1] && r->b1[0] > r->b3[2]) {
		s = sqrt(1.0 + r->b1[0] - r->b2[1] - r->b3[2]) * 2.0;
		q0 = (r->b2[2] - r->b3[1]) / s;
		q1 = 0.25 * s;
		q2 = (r->b2[0] + r->b1[1]) / s;
		q3 = (r->b3[0] + r->b1[2]) / s;
	} else if (r->b2[1] > r->b3[2]) {
		s = sqrt(1.0 + r->b2[1] - r->b1[0] - r->b3[2]) * 2.0;
		q0 = (r->b3[0] - r->b1[2]) / s;
		q1 = (r->b2[0] + r->b1[1]) / s;
		q2 = 0.25 * s;
		q3 = (r->b3[1] + r->b2[2]) / s;
	} else {
		s = sqrt(1.0 + r->b3[2] - r->b1[0] - r->b2[1]) * 2.0;
		q0 = (r->b1[1] - r->b2[0]) / s;
		q1 = (r->b3[0] + r->b1[2]) / s;
		q2 = (r->b3[1] + r->b2[2]) / s;
		q3 = 0.25 * s;
	}
	r->q[0] = q0;
	r->q[1] = q1;
	r->q[2] = q2;
	r->q[3] = q3;
	return 1;
}

/* 由单位四元数（1.0 = 32768）恢复旋转矩阵，列分别为机体 X/Y/Z 轴。 */
static void q_to_R(const s32 q[4], double R[3][3])
{
	double w = q[0] / TEST_ONE_Q15;
	double x = q[1] / TEST_ONE_Q15;
	double y = q[2] / TEST_ONE_Q15;
	double z = q[3] / TEST_ONE_Q15;

	R[0][0] = 1.0 - 2.0 * (y * y + z * z);
	R[0][1] = 2.0 * (x * y - w * z);
	R[0][2] = 2.0 * (x * z + w * y);
	R[1][0] = 2.0 * (x * y + w * z);
	R[1][1] = 1.0 - 2.0 * (x * x + z * z);
	R[1][2] = 2.0 * (y * z - w * x);
	R[2][0] = 2.0 * (x * z - w * y);
	R[2][1] = 2.0 * (y * z + w * x);
	R[2][2] = 1.0 - 2.0 * (x * x + y * y);
}

static int near_i(s32 a, s32 b, s32 tol)
{
	s32 d = a - b;

	return d <= tol && d >= -tol;
}

static void set_msp(ManualSetpointOutput *m, u8 valid, u8 att_valid,
					s32 an, s32 ae, s32 yaw100, s32 yaw_rate)
{
	memset(m, 0, sizeof(*m));
	m->valid = valid;
	m->attitude_valid = att_valid;
	m->q_d[0] = 30000;
	m->q_d[1] = 4000;
	m->q_d[2] = -3000;
	m->q_d[3] = 1000;
	m->T_d_q16 = 12345;
	m->yaw_deg100 = yaw100;
	m->yaw_rate_d_q10 = yaw_rate;
	m->a_n_d_q16 = an;
	m->a_e_d_q16 = ae;
}

static void set_alt(AltitudeMcPosControlOutput *a, u8 valid, s32 ad)
{
	a->a_altz_d_q16 = ad;
	a->vz_d_q16 = 0;
	a->valid = valid;
}

/*
 * 与独立 double 参考比较完整姿态解：
 *   T、q（允许整体变号）、q 的机体 Z 轴、机头水平投影。
 */
static void check_alt_solution(const AttitudeThrustSetpointOutput *out,
							   s32 an, s32 ae, s32 ad, s32 yaw100,
							   s32 yaw_rate)
{
	Ref r;
	double R[3][3], dot, n2, hx, hy, hn, want_hx, want_hy;
	double yaw = yaw100 / 100.0;

	cur_an = an;
	cur_ae = ae;
	cur_ad = ad;
	cur_yaw = yaw100;
	cur_set = 1;
	if (!solve_ref(an / TEST_ONE_Q16, ae / TEST_ONE_Q16,
				   ad / TEST_ONE_Q16, yaw, &r)) {
		fail("reference unexpectedly invalid");
	}
	if (!out->valid) fail("altitude output invalid");
	{
		int te = abs(out->T_d_q16 - (s32)lround(r.T_q16));

		if (te > max_t_err) max_t_err = te;
	}
	if (!near_i(out->T_d_q16, (s32)lround(r.T_q16), 30)) {
		printf("FAIL T=%d want=%.0f\n", out->T_d_q16, r.T_q16);
		fail("thrust magnitude");
	}
	dot = 0.0;
	n2 = 0.0;
	for (int i = 0; i < 4; i++) {
		double qa = out->q_d[i] / TEST_ONE_Q15;

		dot += qa * r.q[i];
		n2 += qa * qa;
	}
	// q 与 -q 表示同一姿态；用绝对值点积检查方向和单位模长。
	if (fabs(dot) < 1.0 && 1.0 - fabs(dot) > max_qdot_err) {
		max_qdot_err = 1.0 - fabs(dot);
	}
	if (fabs(dot) < 0.9995 || fabs(n2 - 1.0) > 0.002) {
		printf("FAIL q dot=%.6f |q|^2=%.6f\n", dot, n2);
		fail("quaternion");
	}
	q_to_R(out->q_d, R);
	for (int i = 0; i < 3; i++) {
		double e = fabs(R[i][2] - r.b3[i]);

		if (e > max_axis_err) max_axis_err = e;
		if (e > 0.01) {
			printf("FAIL body Z[%d]=%.5f want=%.5f\n",
				   i, R[i][2], r.b3[i]);
			fail("body Z");
		}
	}
	// 机头水平投影应等于 [cosψ, sinψ]，即航向保持。
	hx = R[0][0];
	hy = R[1][0];
	hn = sqrt(hx * hx + hy * hy);
	if (hn <= 0.0) fail("nose horizontal projection zero");
	hx /= hn;
	hy /= hn;
	want_hx = cos(deg2rad(yaw));
	want_hy = sin(deg2rad(yaw));
	{
		double he = atan2(hy, hx) - atan2(want_hy, want_hx);

		if (he > TEST_PI) he = 2.0 * TEST_PI - he;
		else if (he < -TEST_PI) he = 2.0 * TEST_PI + he;
		he = fabs(he) * 180.0 / TEST_PI;
		if (he > max_heading_err) max_heading_err = he;
	}
	if (fabs(hx - want_hx) > 0.01 || fabs(hy - want_hy) > 0.01) {
		printf("FAIL nose=(%.5f,%.5f) want=(%.5f,%.5f)\n",
			   hx, hy, want_hx, want_hy);
		fail("heading projection");
	}
	if (out->yaw_rate_ff_q10 != yaw_rate) fail("yaw rate feedforward");
}

static void check_invalid(const AttitudeThrustSetpointOutput *out,
						  const char *what)
{
	if (out->valid || out->T_d_q16 != 0 || out->yaw_rate_ff_q10 != 0
		|| out->q_d[0] != 32768 || out->q_d[1] != 0
		|| out->q_d[2] != 0 || out->q_d[3] != 0) {
		printf("FAIL invalid output: %s valid=%d T=%d yaw=%d q=%d,%d,%d,%d\n",
			   what, out->valid, out->T_d_q16, out->yaw_rate_ff_q10,
			   out->q_d[0], out->q_d[1], out->q_d[2], out->q_d[3]);
		exit(1);
	}
}

int main(void)
{
	ManualSetpointOutput m;
	AltitudeMcPosControlOutput a;
	AttitudeThrustSetpointOutput out;
	Ref hover;

	// 1. Stabilized：原样复制 q_d/T_d/偏航前馈，完全不依赖 Altitude。
	set_msp(&m, 1, 1, 0, 0, 0, 0);
	set_alt(&a, 0, 0);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_STABILIZED, &m, &a, &out);
	if (!out.valid || out.T_d_q16 != 12345 || out.yaw_rate_ff_q10 != 0
		|| out.q_d[0] != 30000 || out.q_d[1] != 4000
		|| out.q_d[2] != -3000 || out.q_d[3] != 1000) {
		fail("stabilized copy");
	}
	m.yaw_rate_d_q10 = -1234;
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_STABILIZED, &m, NULL, &out);
	if (!out.valid || out.yaw_rate_ff_q10 != -1234)
		fail("stabilized no altitude dependency");

	// 2. 输入失效：Stabilized 缺给定/姿态，Altitude 再缺 Altitude 输出。
	set_msp(&m, 0, 1, 0, 0, 0, 0);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_STABILIZED, &m, &a, &out);
	check_invalid(&out, "msp invalid stabilized");
	set_msp(&m, 1, 0, 0, 0, 0, 0);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_STABILIZED, &m, &a, &out);
	check_invalid(&out, "attitude invalid stabilized");

	set_msp(&m, 1, 1, 0, 0, 0, 0);
	set_alt(&a, 0, 0);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_invalid(&out, "alt invalid");
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, NULL, &out);
	check_invalid(&out, "alt null");

	// 3. 悬停：a_d=0，T≈mg，姿态水平，航向投影保持。
	set_alt(&a, 1, 0);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_alt_solution(&out, 0, 0, 0, 0, 0);
	if (!solve_ref(0, 0, 0, 0, &hover)) fail("hover ref");
	if (!near_i(out.T_d_q16, (s32)lround(hover.T_q16), 30)) {
		printf("hover T=%d want=%.0f\n", out.T_d_q16, hover.T_q16);
		fail("hover thrust");
	}
	if (out.q_d[0] < 32760 || abs(out.q_d[1]) > 40
		|| abs(out.q_d[2]) > 40 || abs(out.q_d[3]) > 40) {
		printf("hover q=%d %d %d %d\n", out.q_d[0], out.q_d[1],
			   out.q_d[2], out.q_d[3]);
		fail("hover level attitude");
	}

	// 4. 垂向加速度符号：向上（a_D<0）增大推力，向下（0<a_D<g）减小。
	{
		s32 t_hover = out.T_d_q16;

		set_alt(&a, 1, -65536);  // a_D=-1 m/s²
		AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
		check_alt_solution(&out, 0, 0, -65536, 0, 0);
		if (out.T_d_q16 <= t_hover) fail("up accel thrust increase");

		set_alt(&a, 1, 32768);   // a_D=+0.5 m/s²
		AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
		check_alt_solution(&out, 0, 0, 32768, 0, 0);
		if (out.T_d_q16 >= t_hover) fail("down accel thrust decrease");
	}

	// 5. 北向加速度：机头仍指北，机体 X 轴出现向下分量（低头）。
	set_msp(&m, 1, 1, 65536, 0, 0, 0);
	set_alt(&a, 1, 0);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_alt_solution(&out, 65536, 0, 0, 0, 0);
	{
		double R[3][3];

		q_to_R(out.q_d, R);
		if (R[2][0] <= 0.02) {
			printf("north body X down=%.4f\n", R[2][0]);
			fail("north nose down");
		}
	}

	// 6. 东向加速度：航向仍指北，机体 Y 轴向下（右滚）。
	set_msp(&m, 1, 1, 0, 65536, 0, 0);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_alt_solution(&out, 0, 65536, 0, 0, 0);
	{
		double R[3][3];

		q_to_R(out.q_d, R);
		if (R[2][1] <= 0.02) {
			printf("east body Y down=%.4f\n", R[2][1]);
			fail("east right roll");
		}
	}

	// 7. 非零航向 + 水平/垂向组合，与 float 参考比较。
	set_msp(&m, 1, 1, 78643, -45875, 3000, 777);
	set_alt(&a, 1, 26214);  // a_D=0.4 m/s²
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_alt_solution(&out, 78643, -45875, 26214, 3000, 777);

	set_msp(&m, 1, 1, -131072, 98304, 12000, -333);
	set_alt(&a, 1, -32768);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_alt_solution(&out, -131072, 98304, -32768, 12000, -333);

	// 8. 极小但非零范数：u_D 仅 1/65536 m/s²，不能因中间量截断成零范数。
	set_msp(&m, 1, 1, 0, 0, 0, 0);
	set_alt(&a, 1, MODEL_GRAVITY_Q16 - 1);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_alt_solution(&out, 0, 0, MODEL_GRAVITY_Q16 - 1, 0, 0);

	// 9. 零范数：a_D=g，a_N=a_E=0。
	set_alt(&a, 1, MODEL_GRAVITY_Q16);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_invalid(&out, "zero norm");

	// 10. 退化航向：u 水平且与 y_heading 平行，叉积模长为零，无法定义机头。
	//     ψ=0 时 y_heading 向东，取 u_E=+1/65536 m/s²，即 a_E=-1/65536 m/s²。
	set_msp(&m, 1, 1, 0, -1, 0, 0);
	set_alt(&a, 1, MODEL_GRAVITY_Q16);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_invalid(&out, "degenerate heading");

	// 11. 航向超出 0.01° 整数可解释范围、输入取反溢出。
	set_msp(&m, 1, 1, 0, 0, 18001, 0);
	set_alt(&a, 1, 0);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_invalid(&out, "yaw range");
	set_msp(&m, 1, 1, (s32)0x80000000, 0, 0, 0);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_invalid(&out, "a_N neg overflow");
	set_msp(&m, 1, 1, 0, 0, 0, 0);
	set_alt(&a, 1, (s32)0x80000000);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_invalid(&out, "a_D subtract overflow");

	// 12. 模式切换：Altitude→Stabilized 立即改走复制路径，再切回可重复。
	set_msp(&m, 1, 1, 65536, 0, 4500, 55);
	set_alt(&a, 1, -16384);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	if (!out.valid || out.T_d_q16 == 12345) fail("alt before switch");
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_STABILIZED, &m, &a, &out);
	if (!out.valid || out.T_d_q16 != 12345 || out.yaw_rate_ff_q10 != 55
		|| out.q_d[0] != 30000 || out.q_d[1] != 4000)
		fail("mode switch to stabilized");
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_alt_solution(&out, 65536, 0, -16384, 4500, 55);

	// 13. 未知模式不给有效输出。
	AttitudeThrustSetpoint_Update(7, &m, &a, &out);
	check_invalid(&out, "unknown mode");

	// 14. 反推力边界：a_D=g+1 m/s² 时 u_D=-1 m/s²，b3 向上，
	//     机头水平投影仍应指向期望航向，T≈m×1 m/s²=0.0421 N。
	set_msp(&m, 1, 1, 0, 0, 0, 0);
	set_alt(&a, 1, MODEL_GRAVITY_Q16 + 65536);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_alt_solution(&out, 0, 0, MODEL_GRAVITY_Q16 + 65536, 0, 0);
	{
		double R[3][3];

		q_to_R(out.q_d, R);
		if (R[2][2] > -0.99 || R[0][0] < 0.99 || R[1][0] > 0.01
			|| R[1][0] < -0.01) {
			printf("downward thrust axis/nose wrong: b3z=%.3f nose=(%.3f,%.3f)\n",
				   R[2][2], R[0][0], R[1][0]);
			fail("inverted thrust heading");
		}
		if (!near_i(out.T_d_q16,
					(s32)lround(MODEL_MASS_MG / 1.0e6 * 65536.0), 30)) {
			printf("inverted thrust T=%d\n", out.T_d_q16);
			fail("inverted thrust magnitude");
		}
	}

	set_msp(&m, 1, 1, 0, 0, 9000, 0);
	set_alt(&a, 1, MODEL_GRAVITY_Q16 + 65536);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_alt_solution(&out, 0, 0, MODEL_GRAVITY_Q16 + 65536, 9000, 0);

	// 15. u_D=0 时机头只能竖直，航向不可定义。两种水平分量分别覆盖
	//     叉积非退化但机头水平投影为零，以及叉积本身退化。
	set_msp(&m, 1, 1, -65536, 0, 0, 0);
	set_alt(&a, 1, MODEL_GRAVITY_Q16);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_invalid(&out, "uD=0 aN=-1m/s2");

	set_msp(&m, 1, 1, 0, -65536, 0, 0);
	set_alt(&a, 1, MODEL_GRAVITY_Q16);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_invalid(&out, "uD=0 aE=-1m/s2");

	// 16. 极小非零向量 u=(-1,-1,1) 个 1/65536 m/s² 分量。共同左移放大后
	//     方向仍为 (-1,-1,1)/√3；推力按原始范数舍入为 0 N。
	set_msp(&m, 1, 1, 1, 1, 0, 0);
	set_alt(&a, 1, MODEL_GRAVITY_Q16 - 1);
	AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
	check_alt_solution(&out, 1, 1, MODEL_GRAVITY_Q16 - 1, 0, 0);
	if (out.T_d_q16 != 0) {
		printf("tiny u T=%d\n", out.T_d_q16);
		fail("tiny u thrust rounded to zero");
	}
	{
		double R[3][3];
		const double inv = 0.5773502691896258;

		q_to_R(out.q_d, R);
		if (fabs(R[0][2] + inv) > 0.01
			|| fabs(R[1][2] + inv) > 0.01
			|| fabs(R[2][2] - inv) > 0.01) {
			printf("tiny u b3=(%.5f,%.5f,%.5f)\n",
				   R[0][2], R[1][2], R[2][2]);
			fail("tiny u direction");
		}
	}

	// 17. 质量覆盖用例 u≈[4,0,4] m/s²：a_N=-4、a_E=0、a_D=g-4。
	//     默认 42.1 g 与 -DMODEL_MASS_MG=100000 构建都按当前质量参考。
	{
		s32 u4 = 4 * 65536;
		s32 ad4 = MODEL_GRAVITY_Q16 - u4;
		double T_ref = MODEL_MASS_MG / 1.0e6 * sqrt(32.0) * 65536.0;
		double R[3][3];
		const double inv_sqrt2 = 0.70710678118654752;

		set_msp(&m, 1, 1, -u4, 0, 0, 0);
		set_alt(&a, 1, ad4);
		AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE, &m, &a, &out);
		check_alt_solution(&out, -u4, 0, ad4, 0, 0);
		if (!near_i(out.T_d_q16, (s32)lround(T_ref), 30)) {
			printf("u4 T=%d want=%.1f mass=%d\n",
				   out.T_d_q16, T_ref, MODEL_MASS_MG);
			fail("mass override thrust");
		}
		q_to_R(out.q_d, R);
		if (fabs(R[0][2] - inv_sqrt2) > 0.01
			|| fabs(R[1][2]) > 0.01
			|| fabs(R[2][2] - inv_sqrt2) > 0.01) {
			printf("u4 b3=(%.5f,%.5f,%.5f)\n",
				   R[0][2], R[1][2], R[2][2]);
			fail("u4 direction");
		}
	}

	// 18. 随机扫描：a_D 留在 [-g, 0.9g]，保证 u_D>0，航向构造不退化；
	//     水平加速度覆盖 ±2g，航向覆盖全周。与 double 参考逐点比较。
	{
		u32 seed = 0x12345678u;
		const int g = MODEL_GRAVITY_Q16;
		int checked = 0;

		for (int k = 0; k < 5000; k++) {
			int an, ae, ad, yaw;

			seed = seed * 1664525u + 1013904223u;
			an = (int)(seed % (u32)(4 * g + 1)) - 2 * g;
			seed = seed * 1664525u + 1013904223u;
			ae = (int)(seed % (u32)(4 * g + 1)) - 2 * g;
			seed = seed * 1664525u + 1013904223u;
			ad = -g + (int)(seed % (u32)(190 * g / 100 + 1));
			seed = seed * 1664525u + 1013904223u;
			yaw = (int)(seed % 36001u) - 18000;

			set_msp(&m, 1, 1, an, ae, yaw, 0);
			set_alt(&a, 1, ad);
			AttitudeThrustSetpoint_Update(FLIGHT_MODE_ALTITUDE,
										  &m, &a, &out);
			check_alt_solution(&out, an, ae, ad, yaw, 0);
			checked++;
		}
		printf("random sweep: %d cases ok\n", checked);
	}

	/* 汇总主机与 double 参考的最大偏差，供调参时定位精度损失。 */
	printf("max err: T=%d Q16, bodyZ=%.5f Q15, qdot=%.6f, heading=%.4f deg\n",
		   max_t_err, max_axis_err * TEST_ONE_Q15, max_qdot_err,
		   max_heading_err);
	printf("PASS attitude thrust setpoint: stabilized/level/tilt/"
		   "heading/mode/invalid/random\n");
	return 0;
}
