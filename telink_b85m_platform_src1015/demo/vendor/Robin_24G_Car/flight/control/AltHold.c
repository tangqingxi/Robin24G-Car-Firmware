#include "FlightConfig.h"
#if C_FLIGHT_BARO_EN
#include "AltHold.h"

static s32 abs_s32(s32 v)
{
	return (v < 0) ? -v : v;
}

static s32 clamp_thr(s32 v)
{
	if (v > 1000) return 1000;
	if (v < -1000) return -1000;
	return v;
}

static void exit_mode(AltHold *a, u8 reason)
{
	a->mode = ALT_HOLD_OFF;
	a->exit_reason = reason;
	a->trim = 0;
	a->exit_count++;
}

void AltHold_SetBasePwm(AltHold *a, s32 base_pwm)
{
	// 只在切入前更新；定高期间保持切入时锁存的基础 PWM。
	if (a->mode == ALT_HOLD_OFF) a->base_pwm = base_pwm;
}

void AltHold_Init(AltHold *a)
{
	a->mode = ALT_HOLD_OFF;
	a->exit_reason = ALT_HOLD_EXIT_NONE;
	a->reject_reason = 0;
	a->target_h_q16 = 0;
	a->base_throttle = 0;
	a->base_pwm = 0;
	a->target_vz_q16 = 0;
	a->target_acc_q16 = 0;
	a->stick_target_vz_q16 = 0;
	a->stick_state = 0;
	a->height_locked = 0;
	a->trim = 0;
	a->last_h_q16 = 0;
	a->last_vz_q16 = 0;
	a->return_out = 0;
	a->key_count = 0;
	a->enter_count = 0;
	a->exit_count = 0;
	a->reject_count = 0;
}

s32 AltHold_Update(AltHold *a, u8 key_press, u8 armed, u8 att_ready,
				   u8 alt_valid, s32 h_q16, s32 vz_q16,
				   s32 manual_throttle)
{
	s32 target_trim;

	a->last_h_q16 = h_q16;
	a->last_vz_q16 = vz_q16;

	if (key_press) {
		a->key_count++;
		if (a->mode == ALT_HOLD_ACTIVE) {
			// 切入时的基础推力 + 当前修正作为交回起点，逐拍回到当前手动油门。
			a->return_out = clamp_thr(a->base_throttle + a->trim);
			a->mode = ALT_HOLD_RETURN;
			a->exit_reason = ALT_HOLD_EXIT_SECOND_KEY;
			a->exit_count++;
			a->trim = 0;
			return a->return_out;
		}
		if (a->mode == ALT_HOLD_RETURN) {
			return a->return_out;
		}
		if (!armed) {
			a->reject_reason = ALT_HOLD_REJECT_NOT_ARMED;
		} else if (!att_ready) {
			a->reject_reason = ALT_HOLD_REJECT_ATT;
		} else if (!alt_valid) {
			a->reject_reason = ALT_HOLD_REJECT_ALT;
		} else if (abs_s32(vz_q16) > ALT_HOLD_ENTER_VZ_Q16) {
			a->reject_reason = ALT_HOLD_REJECT_VZ;
		} else {
			a->mode = ALT_HOLD_ACTIVE;
			a->exit_reason = ALT_HOLD_EXIT_NONE;
			a->reject_reason = 0;
			a->target_h_q16 = h_q16;
			a->base_throttle = manual_throttle;
			if (a->base_pwm <= 0) {
				// 未显式传入时按基线手动映射估算，仅作保护。
				s32 fb = manual_throttle;
				if (fb > 307) fb = 307;
				if (fb < -307) fb = -307;
				a->base_pwm = 190 + (fb * 140) / 307;
			}
			a->target_vz_q16 = 0;
			a->target_acc_q16 = 0;
			a->stick_target_vz_q16 = 0;
			a->stick_state = 0;
			a->height_locked = 1;
			a->trim = 0;
			a->enter_count++;
			return clamp_thr(manual_throttle);
		}
		a->reject_count++;
		return clamp_thr(manual_throttle);
	}

	if (a->mode == ALT_HOLD_RETURN) {
		if (!armed) {
			exit_mode(a, ALT_HOLD_EXIT_DISARMED);
			return clamp_thr(manual_throttle);
		}
		if (manual_throttle > a->return_out + ALT_HOLD_RETURN_STEP)
			a->return_out += ALT_HOLD_RETURN_STEP;
		else if (manual_throttle < a->return_out - ALT_HOLD_RETURN_STEP)
			a->return_out -= ALT_HOLD_RETURN_STEP;
		else {
			a->return_out = manual_throttle;
			a->mode = ALT_HOLD_OFF;
		}
		return clamp_thr(a->return_out);
	}

	if (a->mode != ALT_HOLD_ACTIVE) {
		return clamp_thr(manual_throttle);
	}
	if (!armed) {
		exit_mode(a, ALT_HOLD_EXIT_DISARMED);
		return clamp_thr(manual_throttle);
	}
	if (!alt_valid) {
		// 已解锁时高度失效也先平滑交回手动；急停/失联的立即停机仍由安全层处理。
		a->return_out = clamp_thr(a->base_throttle + a->trim);
		a->mode = ALT_HOLD_RETURN;
		a->exit_reason = ALT_HOLD_EXIT_ALT_INVALID;
		a->exit_count++;
		a->trim = 0;
		return a->return_out;
	}
	// PX4 风格：杆控垂速 / 回中刹车 / 锁高。
	// 中位死区 ±80，最大升降速度初值 1.0 m/s，锁高垂速阈值 0.05 m/s。
	if (manual_throttle > 80 || manual_throttle < -80) {
		s32 st = manual_throttle;
		if (st > 307) st = 307;
		if (st < -307) st = -307;
		a->stick_state = 1; // 杆控垂速
		a->height_locked = 0;
		a->target_h_q16 = 0;
		a->stick_target_vz_q16 = -(st * 65536) / 307;
		a->target_vz_q16 = a->stick_target_vz_q16;
	} else {
		if (a->stick_state == 1) {
			a->stick_state = 2; // 回中先刹车
			a->target_vz_q16 = 0;
		}
		if (a->stick_state == 2) {
			a->target_vz_q16 = 0;
			if (vz_q16 <= 3277 && vz_q16 >= -3277) {
				a->target_h_q16 = h_q16; // 垂速接近零后只锁一次
				a->height_locked = 1;
				a->stick_state = 0;
			}
		}
		if (a->stick_state == 0) {
			if (!a->height_locked) {
				a->target_h_q16 = h_q16;
				a->height_locked = 1;
			}
			a->target_vz_q16 = a->target_h_q16 - h_q16;
		}
	}
	if (a->target_vz_q16 > 65536) a->target_vz_q16 = 65536;
	if (a->target_vz_q16 < -65536) a->target_vz_q16 = -65536;
	a->target_acc_q16 = (a->target_vz_q16 - vz_q16) * 4;
	{
		// 推力近似 ∝ PWM²；在锁存基础 PWM 附近线性化。
		// ΔPWM ≈ -base_pwm × a_cmd / (2g)，再把 PWM 修正换成 trim 杆量。
		s32 pwm_corr = -(a->base_pwm * a->target_acc_q16) / 1285816;
		s32 trim_up = ((330 - a->base_pwm) * 1024 + 466) / 467;
		s32 trim_dn = ((a->base_pwm - 60) * 1024 + 466) / 467;
		target_trim = (pwm_corr * 1024) / 467;
		// 只受锁存基础 PWM 到实际 PWM 边界的剩余范围约束。
		if (target_trim > trim_up) target_trim = trim_up;
		if (target_trim < -trim_dn) target_trim = -trim_dn;
	}
	// 定高期间取消每拍 1 单位限速，直接应用已按输出边界裁剪的目标修正。
	a->trim = target_trim;
	return clamp_thr(a->base_throttle + a->trim);
}

#endif
