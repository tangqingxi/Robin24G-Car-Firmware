#include <stdio.h>
#include "AltHold.h"
#include "FlightSafety.h"
#include "UserPwm.h"
#include "MotorMixer.h"

unsigned short LFmotDuty, LBmotDuty, RBmotDuty, RFmotDuty;
void Update4MotPwmDuty(void) {}
void User_pwm_init_func(void) {}
unsigned short CheckPwmDuty(unsigned short duty) { return duty; }

static int near(s32 a, s32 b) { return (a > b ? a - b : b - a) <= 1; }

int main(void)
{
	AltHold a;
	FlightSafety s;
	s32 out, base = 300;

	AltHold_Init(&a);
	if (AltHold_Update(&a, 1, 0, 1, 1, 0, 0, base) != 300
		|| a.mode != ALT_HOLD_OFF || a.reject_reason != ALT_HOLD_REJECT_NOT_ARMED)
		return 1;
	AltHold_Init(&a);
	if (AltHold_Update(&a, 1, 1, 0, 1, 0, 0, base) != 300
		|| a.mode != ALT_HOLD_OFF || a.reject_reason != ALT_HOLD_REJECT_ATT)
		return 1;
	AltHold_Init(&a);
	if (AltHold_Update(&a, 1, 1, 1, 0, 0, 0, base) != 300
		|| a.mode != ALT_HOLD_OFF || a.reject_reason != ALT_HOLD_REJECT_ALT)
		return 1;
	AltHold_Init(&a);
	if (AltHold_Update(&a, 1, 1, 1, 1, 0, ALT_HOLD_ENTER_VZ_Q16 + 1, base) != 300
		|| a.mode != ALT_HOLD_OFF || a.reject_reason != ALT_HOLD_REJECT_VZ)
		return 1;

	AltHold_Init(&a);
	out = AltHold_Update(&a, 1, 1, 1, 1, 0, 0, base);
	if (a.mode != ALT_HOLD_ACTIVE || out != base || a.target_h_q16 != 0)
		return 1;
	// NED 向下为正：低于目标时 h 更大，推力应增加。
	for (int i = 0; i < 30; i++)
		out = AltHold_Update(&a, 0, 1, 1, 1, 65536 / 2, 0, base);
	if (out <= base || a.trim <= 0 || a.trim > ALT_HOLD_TRIM_LIMIT)
		return 1;
	// 第二次按键交还手动。
	out = AltHold_Update(&a, 1, 1, 1, 1, 65536 / 2, 0, base);
	if (a.mode != ALT_HOLD_OFF || out != base
		|| a.exit_reason != ALT_HOLD_EXIT_SECOND_KEY || a.trim != 0)
		return 1;

	AltHold_Init(&a);
	(void)AltHold_Update(&a, 1, 1, 1, 1, 0, 0, base);
	out = AltHold_Update(&a, 0, 1, 1, 1, 0, 0, base + ALT_HOLD_STICK_MOVE + 1);
	if (a.mode != ALT_HOLD_OFF || a.exit_reason != ALT_HOLD_EXIT_STICK_MOVE
		|| out != base + ALT_HOLD_STICK_MOVE + 1)
		return 1;

	FlightSafety_Init(&s);
	(void)FlightSafety_OnKey(&s, FLIGHT_EVENT_DEMO, 1, 1, 1, 1, 1);
	if (!FlightSafety_TakeDemoKey(&s)) return 1;
	// 同一个重复包不能再次触发。
	(void)FlightSafety_OnKey(&s, FLIGHT_EVENT_DEMO, 1, 1, 1, 1, 1);
	if (FlightSafety_TakeDemoKey(&s)) return 1;
	(void)FlightSafety_OnKey(&s, 0, 1, 1, 1, 1, 1);
	(void)FlightSafety_OnKey(&s, FLIGHT_EVENT_DEMO, 1, 1, 1, 1, 1);
	if (!FlightSafety_TakeDemoKey(&s)) return 1;
	(void)FlightSafety_OnKey(&s, FLIGHT_EVENT_ESTOP, 1, 1, 1, 1, 1);
	if (FlightSafety_TakeDemoKey(&s)) return 1;

	(void)near;
	printf("PASS alt hold: reject, enter, low-adds-thrust, key/stick exit\n");
	printf("PASS demo key: edge once, repeat suppressed, estop clears\n");
	return 0;
}
