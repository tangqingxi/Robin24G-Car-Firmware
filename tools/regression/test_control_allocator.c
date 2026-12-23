/*
 * ControlAllocator 主机回归。
 *
 * 覆盖：
 *   - 纯总推力四路等分，零输入有效且可实现；
 *   - 正负滚转/俯仰/偏航对应前、后、左、右四路推力的增减方向；
 *   - 已知四路推力经正向矩阵回算总推力和三轴力矩，再分配还原；
 *   - 负单路推力、超过单路上限时保留请求值并置 feasible=0；
 *   - 无效输入和中间/最终结果不可表示时四路清零。
 *
 * 主机参考使用 double 或整数公式；正式路径只有有界整数运算。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ControlAllocator.h"
#include "MotorMixer.h"
#include "model.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	exit(1);
}

static void run(s32 total, const s32 tau[3], u8 input_valid,
				ControlAllocatorOutput *out)
{
	ControlAllocator_Update(total, tau, input_valid, out);
}

static void check_four(const ControlAllocatorOutput *out, s32 f0, s32 f1,
					   s32 f2, s32 f3, const char *what)
{
	if (out->thrust_q16[0] != f0 || out->thrust_q16[1] != f1
		|| out->thrust_q16[2] != f2 || out->thrust_q16[3] != f3) {
		printf("FAIL %s f=%d/%d/%d/%d want=%d/%d/%d/%d\n", what,
			   out->thrust_q16[0], out->thrust_q16[1],
			   out->thrust_q16[2], out->thrust_q16[3],
			   f0, f1, f2, f3);
		exit(1);
	}
}

int main(void)
{
	ControlAllocatorOutput out;
	s32 tau[3] = { 0, 0, 0 };
	s32 one_n = 65536;

	// 1. 纯总推力：四路等分，每路 10000/65536 N，低于单路上限。
	{
		s32 common = 10000;

		run(4 * common, tau, 1, &out);
		if (!out.valid || !out.feasible) fail("pure total flags");
		check_four(&out, common, common, common, common, "pure total");
	}

	// 2. 纯零输入：四路零、有效且可实现。
	run(0, tau, 1, &out);
	if (!out.valid || !out.feasible) fail("zero input flags");
	check_four(&out, 0, 0, 0, 0, "zero input");

	// 3. 正负三轴力矩的四路增减方向。
	{
		s32 common = 100000;

		tau[0] = 1000;  // 正滚转：左增右减
		tau[1] = 0;
		tau[2] = 0;
		run(4 * common, tau, 1, &out);
		if (!out.valid || out.thrust_q16[2] <= out.thrust_q16[3])
			fail("roll positive direction");
		if (out.thrust_q16[0] != out.thrust_q16[1])
			fail("roll affects front/rear");

		tau[0] = -1000;
		run(4 * common, tau, 1, &out);
		if (out.thrust_q16[2] >= out.thrust_q16[3])
			fail("roll negative direction");

		tau[0] = 0;
		tau[1] = 1000;  // 正俯仰：前增后减
		run(4 * common, tau, 1, &out);
		if (out.thrust_q16[0] <= out.thrust_q16[1])
			fail("pitch positive direction");
		if (out.thrust_q16[2] != out.thrust_q16[3])
			fail("pitch affects left/right");

		tau[1] = -1000;
		run(4 * common, tau, 1, &out);
		if (out.thrust_q16[0] >= out.thrust_q16[1])
			fail("pitch negative direction");

		tau[1] = 0;
		tau[2] = 1000;  // 正偏航：左右增、前后减
		run(4 * common, tau, 1, &out);
		if (!(out.thrust_q16[2] > out.thrust_q16[0]
			  && out.thrust_q16[3] > out.thrust_q16[1]))
			fail("yaw positive direction");

		tau[2] = -1000;
		run(4 * common, tau, 1, &out);
		if (!(out.thrust_q16[2] < out.thrust_q16[0]
			  && out.thrust_q16[3] < out.thrust_q16[1]))
			fail("yaw negative direction");
	}

	// 4. 已知四路推力经正向矩阵回算，再让分配器还原。
	{
		const s32 common = 20000;
		const s32 r = 2048, p = 4096, y = 1024;
		s32 f_front = common + p - y;
		s32 f_rear = common - p - y;
		s32 f_left = common + r + y;
		s32 f_right = common - r + y;
		s32 total = f_front + f_rear + f_left + f_right;

		// τx=Lr×(左−右)，τy=Lp×(前−后)，
		// τz=κ×(−前−后+左+右)。
		tau[0] = (s32)(((long long)MODEL_ARM_ROLL_Q16
					   * (f_left - f_right)) / 4096);
		tau[1] = (s32)(((long long)MODEL_ARM_PITCH_Q16
					   * (f_front - f_rear)) / 4096);
		tau[2] = (s32)(((long long)MODEL_KAPPA_Q16
					   * (-f_front - f_rear + f_left + f_right)) / 4096);
		run(total, tau, 1, &out);
		if (!out.valid || !out.feasible) fail("reconstruct flags");
		check_four(&out, f_front, f_rear, f_left, f_right, "reconstruct");
	}

	// 5. 负单路推力：保留请求值，feasible=0。
	tau[0] = 0;
	tau[1] = 0;
	tau[2] = 8000;
	run(4000, tau, 1, &out);
	if (!out.valid || out.feasible) fail("negative thrust flags");
	if (out.thrust_q16[0] >= 0 || out.thrust_q16[1] >= 0)
		fail("negative thrust retained");

	// 6. 单路超过模型上限：保留请求值，feasible=0。
	tau[0] = tau[1] = tau[2] = 0;
	run(4 * (MOTOR_THRUST_MAX_Q16 + 1000), tau, 1, &out);
	if (!out.valid || out.feasible) fail("over limit flags");
	if (out.thrust_q16[0] != MOTOR_THRUST_MAX_Q16 + 1000)
		fail("over limit retained");

	// 7. 无效输入和不可表示结果：四路清零、valid=0、feasible=0。
	run(one_n, tau, 0, &out);
	check_four(&out, 0, 0, 0, 0, "input invalid");
	if (out.valid || out.feasible) fail("input invalid flags");

	run(-1, tau, 1, &out);
	check_four(&out, 0, 0, 0, 0, "negative total");
	if (out.valid || out.feasible) fail("negative total flags");

	tau[0] = 2147483647;
	tau[1] = 2147483647;
	tau[2] = 2147483647;
	run(2147483647, tau, 1, &out);
	check_four(&out, 0, 0, 0, 0, "overflow");
	if (out.valid || out.feasible) fail("overflow flags");

	// 8. 上限边界：等于上限可实现，超过 1 个计数不可实现。
	tau[0] = tau[1] = tau[2] = 0;
	run(4 * MOTOR_THRUST_MAX_Q16, tau, 1, &out);
	if (!out.valid || !out.feasible) fail("max boundary flags");
	run(4 * (MOTOR_THRUST_MAX_Q16 + 1), tau, 1, &out);
	if (!out.valid || out.feasible) fail("max+1 flags");

	printf("PASS control allocator: total/direction/matrix/feasible/"
		   "invalid, max=%d Q16\n", MOTOR_THRUST_MAX_Q16);
	return 0;
}
