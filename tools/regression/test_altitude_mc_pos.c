/*
 * Altitude 垂向 P–PID 回归。
 *
 * 覆盖高度环、离中垂速直通、估计失效/恢复、退出模式清理、超旧 ±2g
 * 的可表示结果、非零 I/D 和首拍微分初始化。所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Altitude_mc_pos_control.h"
#include "AltitudeMcPosControlTuning.h"
#include "FlightConfig.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	exit(1);
}

static int near_i(int a, int b, int tol)
{
	int d = a - b;

	return d <= tol && d >= -tol;
}

static void run(AltitudeMcPosControlState *s, u8 mode,
				const ManualSetpointOutput *sp,
				s32 h, s32 v_up, u8 vert,
				AltitudeMcPosControlOutput *out)
{
	AltitudeMcPosControl_Update(s, mode, sp, h, v_up, vert,
								FLIGHT_PERIOD_TICKS, out);
}

static void set_sp(ManualSetpointOutput *sp, s32 zref, u8 zref_valid,
				   s32 vz, u8 vz_valid)
{
	memset(sp, 0, sizeof(*sp));
	sp->valid = 1;
	sp->z_ref_q16 = zref;
	sp->z_ref_valid = zref_valid;
	sp->vz_d_q16 = vz;
	sp->vz_valid = vz_valid;
}

int main(void)
{
	AltitudeMcPosControlState s;
	AltitudeMcPosControlOutput out;
	ManualSetpointOutput sp;

	AltitudeMcPosControl_Init(&s);

#if ALT_KVI_Q16 == 0 && ALT_KVD_Q16 == 0
	// 1. 高度环：z_ref=-1 m，实际 h=+0.5 m，即 z=-0.5 m，低于目标；
	//    误差 z_ref-z=-0.5 m，目标垂速为负（向上），加速度为负（NED）。
	set_sp(&sp, -65536, 1, 0, 0);
	run(&s, 1, &sp, 32768, 0, 1, &out);
	if (!out.valid || !near_i(out.a_altz_d_q16, -14745, 20)
		|| !near_i(out.vz_d_q16, -4915, 5)) {
		printf("FAIL height P out=%d valid=%d\n",
			   out.a_altz_d_q16, out.valid);
		return 1;
	}

	// 2. 未锁高：直接采用垂速给定，跳过高度环。
	set_sp(&sp, 0, 0, -32768, 1);
	run(&s, 1, &sp, 131072, 0, 1, &out);
	if (!out.valid || !near_i(out.a_altz_d_q16, -98304, 20)
		|| out.vz_d_q16 != -32768)
		fail("vz direct");

	// 3. 估计失效清状态；恢复首拍 D 历史重新初始化。
	run(&s, 1, &sp, 131072, 0, 0, &out);
	if (out.valid || out.a_altz_d_q16 != 0) fail("vert invalid");
	run(&s, 1, &sp, 131072, 0, 1, &out);
	if (!out.valid || !near_i(out.a_altz_d_q16, -98304, 20))
		fail("vert recovery");

	// 4. 退出 Altitude 清状态；再进入从零积分开始。
	run(&s, 0, &sp, 131072, 0, 1, &out);
	if (out.valid || out.a_altz_d_q16 != 0) fail("mode exit");

	// 5. 可表示但超过旧 ±2g 的结果不被限幅。
	set_sp(&sp, 0, 0, 655360, 1);
	run(&s, 1, &sp, 0, 0, 1, &out);
	if (!out.valid || !near_i(out.a_altz_d_q16, 1966080, 20)) {
		printf("FAIL >2g out=%d valid=%d\n", out.a_altz_d_q16, out.valid);
		return 1;
	}

#endif

	// 6. 无法表示的输入/中间量：标无效，不回绕、不夹边界。
	AltitudeMcPosControl_Init(&s);
	set_sp(&sp, 0, 1, 0, 0);
	run(&s, 1, &sp, (s32)0x80000000, 0, 1, &out);
	if (out.valid || out.a_altz_d_q16 != 0) fail("overflow invalid");

#if ALT_KVI_Q16 != 0
	// 7. 非零 I：首拍开始累加，输出应包含 I 项。
	{
		AltitudeMcPosControlState si;

		AltitudeMcPosControl_Init(&si);
		set_sp(&sp, 0, 0, 32768, 1);
		run(&si, 1, &sp, 0, 0, 1, &out);
		// P=3×0.5=1.5 m/s²；首拍 I≈1×0.5×0.005=0.0025 m/s²。
		if (!out.valid || !near_i(out.a_altz_d_q16, 98467, 3))
			fail("I first tick");
		run(&si, 1, &sp, 0, 0, 1, &out);
		if (!near_i(out.a_altz_d_q16, 98630, 5)) fail("I second tick");
		// 输入失效后积分清零，恢复首拍回到 P+I 单拍值。
		run(&si, 1, &sp, 0, 0, 0, &out);
		run(&si, 1, &sp, 0, 0, 1, &out);
		if (!near_i(out.a_altz_d_q16, 98467, 3)) fail("I reset");
	}
#endif

#if ALT_KVD_Q16 != 0
	// 8. 非零 D：首拍 D=0；只改给定时实测垂速不变，D 仍为 0；
	//    实测垂速变化后才产生 D。
	{
		AltitudeMcPosControlState sd;

		AltitudeMcPosControl_Init(&sd);
		set_sp(&sp, 0, 0, 32768, 1);
		run(&sd, 1, &sp, 0, 0, 1, &out);
		if (!near_i(out.a_altz_d_q16, 98304, 20))
			fail("D first tick kick");
		set_sp(&sp, 0, 0, 65536, 1);  // 给定阶跃，实测 v 不变
		run(&sd, 1, &sp, 0, 0, 1, &out);
		if (!near_i(out.a_altz_d_q16, 196608, 20))
			fail("D setpoint step kick");
		// 实测 v_D=-v_up=+0.1 m/s，dv=0.1，dt=5ms，D=-1×0.1/0.005=-20m/s²。
		run(&sd, 1, &sp, 0, -6554, 1, &out);
		// e=0.9 m/s，P=2.7；D=-20 m/s²；合计约 -1.1338e6 Q16。
		if (!near_i(out.a_altz_d_q16, -1133773, 2000)) {
			printf("D out=%d\n", out.a_altz_d_q16);
			fail("D measured derivative");
		}
	}
#endif

	printf("PASS altitude mc pos: height/vz/invalid/overflow%s%s\n",
		   ALT_KVI_Q16 ? " I" : "", ALT_KVD_Q16 ? " D" : "");
	return 0;
}
