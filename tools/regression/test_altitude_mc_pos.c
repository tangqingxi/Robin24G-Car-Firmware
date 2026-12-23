/*
 * Altitude 垂向 P–PID 回归。
 *
 * 覆盖高度环、离中垂速直通、估计失效/恢复、退出模式清理、超过旧 ±2g
 * 但仍可表示的输出、非零 I/D 和首拍微分初始化。
 *
 * 主机整数与物理量换算（只在本文件使用）：
 *   - 高度 h / 目标高度 z_ref：1 m 编码为 65536；例如 z_ref=-65536 表示
 *     目标在 NED 下 -1 m（即向上 1 m）。
 *   - 垂速：1 m/s 编码为 65536；向上为负，向下为正。
 *   - 加速度：1 m/s² 编码为 65536；NED 下向上为负。
 *   - 控制周期由 FLIGHT_PERIOD_TICKS 决定，本用例为 5 ms。
 * 所有注释使用中文。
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

	// 5. 结果超过旧版 ±2g 限幅但仍在整数可表示范围内，应原样输出，
	//    不能用历史限幅掩盖大给定。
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

#if ALT_KVI_Q16 == 655
	// 7. Ki=0.01、e=0.02 m/s、dt=5 ms，持续 10 s，积分约 0.002 m/s²。
	{
		AltitudeMcPosControlState si;

		AltitudeMcPosControl_Init(&si);
		set_sp(&sp, 0, 0, 1311, 1);  // 0.02 m/s
		for (int i = 0; i < 2000; i++) {
			run(&si, 1, &sp, 0, 0, 1, &out);
		}
		// P=3 1/s × 0.02 m/s = 0.06 m/s²，I 累积约 0.002 m/s²，
		// 合计约 0.062 m/s²。
		if (!out.valid || !near_i(out.a_altz_d_q16, 4063, 4)) {
			printf("I 10s out=%d\n", out.a_altz_d_q16);
			fail("I long integration");
		}
		printf("I 10s output=%d Q16\n", out.a_altz_d_q16);
		// 反向误差持续 10 s，积分回到零附近。
		set_sp(&sp, 0, 0, -1311, 1);
		for (int i = 0; i < 2000; i++) {
			run(&si, 1, &sp, 0, 0, 1, &out);
		}
		if (!near_i(out.a_altz_d_q16, -3932, 4)) {
			printf("I reverse out=%d\n", out.a_altz_d_q16);
			fail("I reverse integration");
		}
		printf("I reverse output=%d Q16\n", out.a_altz_d_q16);
		// 输入失效清积分和余数，恢复首拍只剩 P。
		run(&si, 1, &sp, 0, 0, 0, &out);
		set_sp(&sp, 0, 0, 1311, 1);
		run(&si, 1, &sp, 0, 0, 1, &out);
		if (!near_i(out.a_altz_d_q16, 3932, 2)) fail("I reset");
	}
#elif ALT_KVI_Q16 == 65536
	// Ki=1、e=±0.5 m/s、dt=5 ms：首拍 P=1.5、I≈0.0025 m/s²，
	// 输出约 ±1.5025 m/s²。两个方向都从新状态开始。
	{
		AltitudeMcPosControlState sk;
		s32 mag;

		AltitudeMcPosControl_Init(&sk);
		set_sp(&sp, 0, 0, 32768, 1);
		run(&sk, 1, &sp, 0, 0, 1, &out);
		if (!out.valid || !near_i(out.a_altz_d_q16, 98467, 3)) {
			printf("I K1 plus out=%d\n", out.a_altz_d_q16);
			fail("I K1 plus");
		}
		printf("I K1 plus output=%d Q16\n", out.a_altz_d_q16);
		// 50 Hz 垂向环每拍 20 ms，误差 0.5 m/s，首拍加速度应为 1.51 m/s²。
		AltitudeMcPosControl_Init(&sk);
		AltitudeMcPosControl_Update(&sk, 1, &sp, 0, 0, 1, 4 * FLIGHT_PERIOD_TICKS, &out);
		if (!out.valid || !near_i(out.a_altz_d_q16, 98959, 3)) fail("I 20ms");
		AltitudeMcPosControl_Init(&sk);
		set_sp(&sp, 0, 0, -32768, 1);
		run(&sk, 1, &sp, 0, 0, 1, &out);
		mag = out.a_altz_d_q16 < 0 ? -out.a_altz_d_q16 : out.a_altz_d_q16;
		if (!out.valid || out.a_altz_d_q16 >= 0 || !near_i(mag, 98467, 3)) {
			printf("I K1 minus out=%d\n", out.a_altz_d_q16);
			fail("I K1 minus");
		}
		printf("I K1 minus output=%d Q16\n", out.a_altz_d_q16);
	}
#elif ALT_KVI_Q16 == 655360000
	// Ki=10000、e=±4 m/s、dt=5 ms：P=12 m/s²、I 增量=200 m/s²，
	// 输出应为 ±212 m/s²。Ki×e 的 Q16 中间值虽超过 s32，但计入 dt 后
	// 的积分结果仍可表示，必须正常输出。
	{
		AltitudeMcPosControlState si;

		AltitudeMcPosControl_Init(&si);
		set_sp(&sp, 0, 0, 4 * 65536, 1);
		run(&si, 1, &sp, 0, 0, 1, &out);
		if (!out.valid || !near_i(out.a_altz_d_q16, 212 * 65536, 3)) {
			printf("Ki10000 plus out=%d valid=%d\n",
				   out.a_altz_d_q16, out.valid);
			fail("I wide positive");
		}
		printf("Ki10000 plus output=%d Q16\n", out.a_altz_d_q16);

		AltitudeMcPosControl_Init(&si);
		set_sp(&sp, 0, 0, -4 * 65536, 1);
		run(&si, 1, &sp, 0, 0, 1, &out);
		if (!out.valid || !near_i(out.a_altz_d_q16, -212 * 65536, 3)) {
			printf("Ki10000 minus out=%d valid=%d\n",
				   out.a_altz_d_q16, out.valid);
			fail("I wide negative");
		}
		printf("Ki10000 minus output=%d Q16\n", out.a_altz_d_q16);

		// 计入 dt 后积分仍超出 s32：本拍必须无效并清零。
		AltitudeMcPosControl_Init(&si);
		set_sp(&sp, 0, 0, 50000000, 1);
		run(&si, 1, &sp, 0, 0, 1, &out);
		if (out.valid || out.a_altz_d_q16 != 0) {
			printf("Ki10000 overflow out=%d valid=%d\n",
				   out.a_altz_d_q16, out.valid);
			fail("I wide overflow");
		}
		printf("Ki10000 overflow -> invalid\n");
	}
#endif

#if ALT_KVD_Q16 != 0
	// 8. Kd=0.1：首拍 D=0；给定阶跃不触发 D；实测垂速变化
	//    1/65536 m/s、dt=5 ms，D≈-20/65536 m/s²。反向变化符号相反。
	{
		AltitudeMcPosControlState sd;

		AltitudeMcPosControl_Init(&sd);
		set_sp(&sp, 0, 0, 32768, 1);
		run(&sd, 1, &sp, 0, 0, 1, &out);
		if (!near_i(out.a_altz_d_q16, 98304, 2))
			fail("D first tick kick");
		set_sp(&sp, 0, 0, 65536, 1);  // 给定阶跃，实测 v 不变
		run(&sd, 1, &sp, 0, 0, 1, &out);
		if (!near_i(out.a_altz_d_q16, 196608, 2))
			fail("D setpoint step kick");
		// v_D 增加 1/65536 m/s，dv 即 1 个计数；D≈-20/65536 m/s²。
		run(&sd, 1, &sp, 0, -1, 1, &out);
		if (!near_i(out.a_altz_d_q16, 196585, 3)) {
			printf("D forward out=%d\n", out.a_altz_d_q16);
			fail("D measured derivative");
		}
		printf("D forward output=%d Q16\n", out.a_altz_d_q16);
		// 反向变化 dv=-1，D=+20。
		run(&sd, 1, &sp, 0, 0, 1, &out);
		if (!near_i(out.a_altz_d_q16, 196628, 3)) {
			printf("D reverse out=%d\n", out.a_altz_d_q16);
			fail("D reverse derivative");
		}
		printf("D reverse output=%d Q16\n", out.a_altz_d_q16);
		// 失效恢复首拍重新初始化历史，D=0。
		run(&sd, 1, &sp, 0, 0, 0, &out);
		run(&sd, 1, &sp, 0, -1, 1, &out);
		if (!near_i(out.a_altz_d_q16, 196605, 3))
			fail("D recovery first tick");

		// Kd=0.1、实测 NED 垂速增加 66/65536 m/s、给定为零：
		// P≈-198/65536 m/s²，D≈-1320/65536 m/s²，合计约 -0.0232 m/s²。
		AltitudeMcPosControl_Init(&sd);
		set_sp(&sp, 0, 0, 0, 1);
		run(&sd, 1, &sp, 0, 0, 1, &out);
		run(&sd, 1, &sp, 0, -66, 1, &out);
		if (!out.valid || !near_i(out.a_altz_d_q16, -1518, 5)) {
			printf("D 66LSB out=%d\n", out.a_altz_d_q16);
			fail("D 66 LSB derivative");
		}
		printf("D 66LSB output=%d Q16 (P~-198, D~-1320)\n",
			   out.a_altz_d_q16);
	}
#endif

	printf("PASS altitude mc pos: height/vz/invalid/overflow%s%s\n",
		   ALT_KVI_Q16 ? " I" : "", ALT_KVD_Q16 ? " D" : "");
	return 0;
}
