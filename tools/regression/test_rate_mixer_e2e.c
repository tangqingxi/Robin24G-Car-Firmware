/*
 * 角速度误差 → 目标力矩 → 四路 PWM 端到端回归。
 *
 * 覆盖：
 *   1. 基础 PWM 190、零误差：四路 190；
 *   2. 仅俯仰角速度误差 +1 rad/s：前/后 199/181，左/右 190；
 *   3. 仅俯仰角速度误差 -1 rad/s：前/后 181/199，左/右 190。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "model.h"
#include "RateTorque.h"
#include "MotorMixer.h"

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static int check_pwm(const MotorMixerOutput *o, int front, int rear,
					 int left, int right, const char *what)
{
	if (o->front != front || o->rear != rear
		|| o->left != left || o->right != right) {
		printf("FAIL %s pwm=%u/%u/%u/%u want=%d/%d/%d/%d\n", what,
			   o->front, o->rear, o->left, o->right,
			   front, rear, left, right);
		return 1;
	}
	return 0;
}

static int run_case(int pitch_err_q10, int front, int rear,
					const char *what)
{
	RateTorque rt;
	MotorMixerOutput out;
	int target[3] = { 0, pitch_err_q10, 0 };
	int gyro[3] = { 0, 0, 0 };

	memset(&rt, 0, sizeof(rt));
	memset(&out, 0, sizeof(out));
	RateTorque_Init(&rt);
	RateTorque_Update(&rt, target, gyro);
	MotorMixer_Allocate(190, rt.tau_cmd, &out);
	if (check_pwm(&out, front, rear, 190, 190, what)) {
		return 1;
	}
	printf("%s: pitch_err=%d Q10, alpha=%d Q16, tau=%d Q20, "
		   "PWM=%u/%u/%u/%u\n",
		   what, target[1] - gyro[1], rt.alpha_cmd[1],
		   rt.tau_cmd[1], out.front, out.rear, out.left, out.right);
	return 0;
}

int main(void)
{
	// 零误差：四路 190。
	{
		RateTorque rt;
		MotorMixerOutput out;
		int target[3] = { 0, 0, 0 };
		int gyro[3] = { 0, 0, 0 };

		memset(&rt, 0, sizeof(rt));
		memset(&out, 0, sizeof(out));
		RateTorque_Init(&rt);
		RateTorque_Update(&rt, target, gyro);
		MotorMixer_Allocate(190, rt.tau_cmd, &out);
		if (check_pwm(&out, 190, 190, 190, 190, "零误差")) {
			return 1;
		}
		printf("零误差: tau=%d/%d/%d, PWM=190/190/190/190\n",
			   rt.tau_cmd[0], rt.tau_cmd[1], rt.tau_cmd[2]);
	}

	if (run_case(1024, 199, 181, "俯仰 +1 rad/s")) {
		return 1;
	}
	if (run_case(-1024, 181, 199, "俯仰 -1 rad/s")) {
		return 1;
	}

	if (FLIGHT_ALPHA_KP_PITCH_Q16 != 18 * 65536) {
		fail("俯仰角速度 P 参数被改动");
	}
	if (MODEL_INERTIA_PITCH_Q20 != 63) {
		fail("俯仰惯量参数被改动");
	}
	printf("PASS rate/mixer e2e: base=190, pitch ±1 rad/s -> "
		   "199/181 and 181/199\n");
	return 0;
}
