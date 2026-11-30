#include "FlightConfig.h"
#if C_AUTO_ALT
#include "AutoAlt.h"

AutoAltDiag g_auto_alt;
static u8 s_state;
static u8 s_rearm;
static s32 s_target_h;
static s32 s_target_vz;
static s32 s_out;
static s32 s_return_out;

#define AUTO_FB_HOVER ((AUTO_ALT_HOVER_PWM - 190) * 307 / 140)

static s32 clamp(s32 v, s32 lo, s32 hi)
{
	if (v < lo) return lo;
	if (v > hi) return hi;
	return v;
}

void AutoAlt_Init(void)
{
	g_auto_alt.magic = 0x41554C31u; // "AUL1"
	g_auto_alt.state = 0;
	g_auto_alt.rearm = 0;
	g_auto_alt.target_vz_q16 = 0;
	g_auto_alt.target_h_q16 = 0;
	g_auto_alt.h_q16 = 0;
	g_auto_alt.vz_q16 = 0;
	g_auto_alt.manual = 0;
	g_auto_alt.out = 0;
	g_auto_alt.out_pwm = 0;
	g_auto_alt.lock_count = 0;
	g_auto_alt.invalid_count = 0;
	for (int i = 0; i < 4; i++) g_auto_alt.actual_pwm[i] = 0;
	s_state = 0;
	s_rearm = 0;
	s_target_h = 0;
	s_target_vz = 0;
	s_out = 0;
	s_return_out = 0;
}

void AutoAlt_Update(u8 armed, u8 alt_valid, s32 h_q16, s32 vz_q16,
					s32 manual_throttle)
{
	g_auto_alt.h_q16 = h_q16;
	g_auto_alt.vz_q16 = vz_q16;
	g_auto_alt.manual = manual_throttle;

	if (!armed) {
		s_state = 0;
		s_target_h = 0;
		s_target_vz = 0;
		s_rearm = 0;
		s_out = manual_throttle;
		goto done;
	}

	if (!alt_valid) {
		if (s_state >= 1 && s_state <= 3) {
			g_auto_alt.invalid_count++;
			s_return_out = s_out;
			s_state = 4; // 失效平滑回手动
		}
		s_target_h = 0;
	}

	// 回中死区：只有先回中才允许恢复后重新起飞。
	if (manual_throttle <= AUTO_ALT_DEADZONE
		&& manual_throttle >= -AUTO_ALT_DEADZONE && s_rearm) {
		s_rearm = 0;
	}

	if (s_state == 4) {
		// 估计失效：从当前自动输出逐步交回手动油门。
		if (s_return_out > manual_throttle + 4) s_return_out -= 4;
		else if (s_return_out < manual_throttle - 4) s_return_out += 4;
		else {
			s_return_out = manual_throttle;
			s_state = 0;
			s_rearm = 1;
		}
		s_out = s_return_out;
		goto done;
	}

	if (s_state == 0) {
		s_out = manual_throttle; // 地面保持原怠速
		if (manual_throttle > AUTO_ALT_DEADZONE && alt_valid && !s_rearm) {
			s_state = 1; // 推过死区，进入杆控垂速
			s_target_h = 0;
			s_target_vz = 0;
		}
		goto done;
	}

	if (s_state == 1) {
		// 杆控垂速：死区边缘为 0，满杆为 ±1 m/s。
		if (manual_throttle > AUTO_ALT_DEADZONE) {
			s32 st = clamp(manual_throttle, 0, 307) - AUTO_ALT_DEADZONE;
			s_target_vz = -(st * AUTO_ALT_VZ_MAX_Q16) / (307 - AUTO_ALT_DEADZONE);
			s_target_h = 0;
		} else if (manual_throttle < -AUTO_ALT_DEADZONE) {
			s32 st = -clamp(manual_throttle, -307, 0) - AUTO_ALT_DEADZONE;
			s_target_vz = (st * AUTO_ALT_VZ_MAX_Q16) / (307 - AUTO_ALT_DEADZONE);
			s_target_h = 0;
		} else {
			s_state = 2; // 回中：开始限加速度刹车
		}
	}

	if (s_state == 2) {
		// 只对垂速指令做限加速度平滑，高度 P 暂停。
		if (s_target_vz > AUTO_ALT_BRAKE_STEP_Q16)
			s_target_vz -= AUTO_ALT_BRAKE_STEP_Q16;
		else if (s_target_vz < -AUTO_ALT_BRAKE_STEP_Q16)
			s_target_vz += AUTO_ALT_BRAKE_STEP_Q16;
		else
			s_target_vz = 0;
		if (s_target_vz == 0 && vz_q16 <= AUTO_ALT_LOCK_VZ_Q16
			&& vz_q16 >= -AUTO_ALT_LOCK_VZ_Q16) {
			s_target_h = h_q16; // 只锁一次
			s_state = 3;
			g_auto_alt.lock_count++;
		}
	}

	if (s_state == 3) {
		if (manual_throttle > AUTO_ALT_DEADZONE
			|| manual_throttle < -AUTO_ALT_DEADZONE) {
			s_state = 1; // 再次动杆，解除旧高度目标
			s_target_h = 0;
			s_target_vz = 0;
		} else {
			s_target_vz = clamp(s_target_h - h_q16,
								-AUTO_ALT_VZ_MAX_Q16,
								AUTO_ALT_VZ_MAX_Q16);
		}
	}

	if (s_state == 1 || s_state == 2 || s_state == 3) {
		s32 acc = (s_target_vz - vz_q16) * 4;
		s32 pwm_corr = -(AUTO_ALT_HOVER_PWM * acc) / 1285816;
		s_out = AUTO_FB_HOVER + (pwm_corr * 307) / 140;
		s_out = clamp(s_out, -1000, 1000);
	}

done:
	g_auto_alt.state = s_state;
	g_auto_alt.rearm = s_rearm;
	g_auto_alt.target_vz_q16 = s_target_vz;
	g_auto_alt.target_h_q16 = s_target_h;
	g_auto_alt.out = s_out;
	g_auto_alt.out_pwm = (u16)clamp(190 + (s_out * 140) / 307, 60, 330);
}

void AutoAlt_Actual(u16 p0, u16 p1, u16 p2, u16 p3)
{
	g_auto_alt.actual_pwm[0] = p0;
	g_auto_alt.actual_pwm[1] = p1;
	g_auto_alt.actual_pwm[2] = p2;
	g_auto_alt.actual_pwm[3] = p3;
}
#endif
