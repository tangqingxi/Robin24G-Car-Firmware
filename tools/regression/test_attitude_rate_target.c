/*
 * 姿态外环目标角速度回归。
 *
 * 覆盖：
 *   1. roll/pitch 目标角速度可超过 ±4 rad/s（不再硬限幅）；
 *   2. 提高 yaw 摇杆增益后，±3 rad/s 以上的目标原样进入角速度环；
 *   3. yaw 中位仍为零；
 *   4. ±30° 目标倾角限幅继续保留。
 * 本用例必须用 -DFLIGHT_YAW_STICK_RATE_GAIN_Q10=4096 构建。
 * 所有注释使用中文。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FlightConfig.h"
#include "AttitudeControl.h"

#if FLIGHT_YAW_STICK_RATE_GAIN_Q10 <= 3072
#error "本回归必须用更高的 FLIGHT_YAW_STICK_RATE_GAIN_Q10 构建"
#endif

static int fail(const char *what)
{
	printf("FAIL %s\n", what);
	return 1;
}

static euler_q_t level_att(void)
{
	euler_q_t q;

	memset(&q, 0, sizeof(q));
	q.q[0] = 32767;
	return q;
}

int main(void)
{
	AttitudeControl ac;
	euler_q_t q = level_att();
	int cmd[4] = { 0, 0, 0, 0 };
	int roll_high;
	int pitch_high;
	int yaw_high;

	// 先给一次有效杆量，让外环进入有效状态。
	AttitudeControl_Init(&ac);
	AttitudeControl_OnStick(&ac, cmd);

	// 构造 Q15 叉积满量程：目标向上方向与水平实际方向正交。
	ac.tgt_up[0] = 0;
	ac.tgt_up[1] = -32768;
	ac.tgt_up[2] = 0;
	AttitudeControl_Update(&ac, &q);
	if (ac.tgt_rate[0] != 6000) {
		printf("FAIL roll 目标角速度=%d，应超过 4 rad/s 且不被夹紧\n",
			   ac.tgt_rate[0]);
		return 1;
	}
	if (ac.tgt_rate[0] <= 4 * 1024) {
		fail("roll 目标未超过 4 rad/s");
	}
	roll_high = ac.tgt_rate[0];

	ac.tgt_up[0] = 32768;
	ac.tgt_up[1] = 0;
	ac.tgt_up[2] = 0;
	AttitudeControl_Update(&ac, &q);
	if (ac.tgt_rate[1] != 6000) {
		printf("FAIL pitch 目标角速度=%d，应超过 4 rad/s 且不被夹紧\n",
			   ac.tgt_rate[1]);
		return 1;
	}
	if (ac.tgt_rate[1] <= 4 * 1024) {
		fail("pitch 目标未超过 4 rad/s");
	}
	pitch_high = ac.tgt_rate[1];

	// 提高 yaw 摇杆增益后，满杆目标应超过 3 rad/s；中位为零。
	cmd[1] = FLIGHT_STICK_MAX;
	AttitudeControl_OnStick(&ac, cmd);
	AttitudeControl_Update(&ac, &q);
	if (ac.tgt_rate[2] != FLIGHT_YAW_STICK_RATE_GAIN_Q10) {
		printf("FAIL yaw 满杆目标=%d，应为 %d\n", ac.tgt_rate[2],
			   FLIGHT_YAW_STICK_RATE_GAIN_Q10);
		return 1;
	}
	if (ac.tgt_rate[2] <= 3 * 1024) {
		fail("yaw 目标未超过 3 rad/s");
	}
	yaw_high = ac.tgt_rate[2];

	cmd[1] = -FLIGHT_STICK_MAX;
	AttitudeControl_OnStick(&ac, cmd);
	AttitudeControl_Update(&ac, &q);
	if (ac.tgt_rate[2] != -FLIGHT_YAW_STICK_RATE_GAIN_Q10) {
		printf("FAIL yaw 负满杆目标=%d\n", ac.tgt_rate[2]);
		return 1;
	}

	cmd[1] = 0;
	AttitudeControl_OnStick(&ac, cmd);
	AttitudeControl_Update(&ac, &q);
	if (ac.tgt_rate[2] != 0) {
		fail("yaw 中位目标不为零");
	}

	// ±30° 目标倾角限幅仍保留（即使直接传入超范围杆量）。
	cmd[1] = 0;
	cmd[3] = FLIGHT_STICK_MAX;
	AttitudeControl_OnStick(&ac, cmd);
	if (ac.tgt_att[0] != FLIGHT_MAX_TILT_DEG100) {
		printf("FAIL 满杆 roll 目标角=%d\n", ac.tgt_att[0]);
		return 1;
	}
	cmd[3] = FLIGHT_STICK_MAX * 2;
	AttitudeControl_OnStick(&ac, cmd);
	if (ac.tgt_att[0] != FLIGHT_MAX_TILT_DEG100) {
		printf("FAIL 超范围 roll 目标角=%d，应继续夹到 30°\n",
			   ac.tgt_att[0]);
		return 1;
	}

	printf("PASS attitude rate target: roll/pitch=%d/%d Q10, "
		   "yaw=%d Q10, tilt=%d",
		   roll_high, pitch_high, yaw_high, ac.tgt_att[0]);
	putchar(10);
	return 0;
}
