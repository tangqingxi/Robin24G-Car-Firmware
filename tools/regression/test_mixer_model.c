/*
 * MotorMixer 机型参数接入回归。
 *
 * 验证 pitch 混控系数由 flight/model.h 的 roll/pitch 力臂比派生后仍为
 * 2400，并用硬编码旧系数 2880/2400/1920 的参考混控核对：同样的混控
 * 输入得到完全相同的四路 PWM。所有注释使用中文。
 */
#include <stdio.h>

#include "MotorMixer.h"

/* 参考混控：使用模型整理前的旧系数 2880/2400/1920。
 * 只用于不触发差动限幅和统一缩放的小输入。 */
static int ref_yaw_shift(int v, int shift)
{
	int a = (v < 0) ? -v : v;

	a >>= shift;
	return (v < 0) ? -a : a;
}

static void ref_mix(int thrust, int corr_roll, int corr_pitch,
					int corr_yaw, int out[4])
{
	int dr = (corr_roll * 2880) >> 16;
	int dp = (corr_pitch * 2400) >> 16;
	int dy = ref_yaw_shift(corr_yaw * 1920, 16);

	out[0] = thrust + dp - dy;
	out[1] = thrust - dp - dy;
	out[2] = thrust + dr + dy;
	out[3] = thrust - dr + dy;
}

static int check_case(int thrust, int cr, int cp, int cy)
{
	MotorMixerOutput actual;
	int expect[4];
	int actual4[4];

	ref_mix(thrust, cr, cp, cy, expect);
	MotorMixer_Mix(thrust, cr, cp, cy, &actual);
	actual4[0] = actual.front;
	actual4[1] = actual.rear;
	actual4[2] = actual.left;
	actual4[3] = actual.right;

	/* 参考输入故意远离限幅边界，若出现统一缩放说明用例选错。 */
	if (actual.limited) {
		printf("FAIL mixer scaled at thr=%d corr=%d/%d/%d\n",
			   thrust, cr, cp, cy);
		return 1;
	}
	for (int i = 0; i < 4; i++) {
		if (actual4[i] != expect[i]) {
			printf("FAIL mixer pwm[%d] got=%d want=%d "
				   "thr=%d corr=%d/%d/%d\n",
				   i, actual4[i], expect[i], thrust, cr, cp, cy);
			return 1;
		}
	}
	return 0;
}

int main(void)
{
	if (MOTOR_PITCH_DIFF_GAIN_Q16 != 2400) {
		printf("FAIL pitch gain=%d want=2400\n",
			   MOTOR_PITCH_DIFF_GAIN_Q16);
		return 1;
	}

	if (check_case(190, 256, -256, 128)) return 1;
	if (check_case(190, -512, 512, -256)) return 1;
	if (check_case(80, 400, 400, 200)) return 1;
	if (check_case(320, -400, -400, -200)) return 1;

	printf("PASS mixer model: pitch gain=%d, 4 cases match legacy pwm\n",
		   MOTOR_PITCH_DIFF_GAIN_Q16);
	return 0;
}
