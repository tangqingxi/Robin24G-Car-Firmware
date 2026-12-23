/*
 * 用现有 C 混控实现核对正负输入和四路 PWM。
 * 杆量为原始计数 ±307，推力与 PWM 均为占空比计数；
 * 正负对称输入应给出对称的差动，中位输入四路相等。
 */
#include <stdio.h>
#include "MotorMixer.h"

static int check_case(int fb, int roll, int pitch, int yaw,
					  int want[4])
{
	int thrust = MotorMixer_Thrust(fb);
	MotorMixerOutput out;

	MotorMixer_Mix(thrust, roll, pitch, yaw, &out);
	printf("fb=%d corr=%d,%d,%d thrust=%d pwm=%d,%d,%d,%d\n",
		   fb, roll, pitch, yaw, thrust,
		   out.front, out.rear, out.left, out.right);
	if (out.front != want[0] || out.rear != want[1]
		|| out.left != want[2] || out.right != want[3]) {
		printf("FAIL mixer case\n");
		return 1;
	}
	return 0;
}

int main(void)
{
	int a[4] = { 290, 310, 382, 338 };
	int b[4] = { 70, 66, 45, 59 };
	int c[4] = { 190, 190, 190, 190 };

	if (check_case(307, 512, -256, 1024, a)) return 1;
	if (check_case(-307, -512, 256, -1024, b)) return 1;
	if (check_case(0, 0, 0, 0, c)) return 1;
	printf("PASS mixer reference: positive/negative/neutral\n");
	return 0;
}
