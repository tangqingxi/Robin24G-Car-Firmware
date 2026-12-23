/*
 * 手动给定模块：输入遥控杆量和估计状态，输出供后续控制器读取的给定。
 *
 * 机体系 FRD：X 向前、Y 向右、Z 向下；局部水平系 NED：N 向北、E 向东、D 向下。
 * 气压估计给出高度 h 和垂速 v_up，均向上为正，因此内部换算为
 * z = -h、v_D = -v_up，统一按 NED 向下为正参与高度控制。
 *
 * cmd[0..3] 依次是油门、偏航、俯仰、横滚；满行程 ±307、中位 0。
 * 右滚、前推、右偏航、上推油门为正。前推俯仰杆对应低头。
 * 横滚与俯仰会归一化成单位杆量，再按倾角上限生成倾斜；油门和偏航直接
 * 用杆量占满行程的比例映射到推力和偏航角速度，避免多一次定点取整。
 *
 * 两模式共用横滚、俯仰目标，自稳给总推力，定高给高度或垂速。
 */
#include "ManualSetpoint.h"
#include "FlightConfig.h"
#include "FlightTuning.h"
#include "MotorMixer.h"
#include "ManualSetpointTuning.h"

#define MS_Q15_ONE       32768
#define MS_HALF_DEG100   9000
#define MS_S32_MIN       (-2147483647 - 1)
/* 对称舍入除法：结果四舍五入到最近整数，正负半值都向远离零的方向舍入。
 * 调用前须保证 |分子| + floor(分母/2) 仍在 s32 范围内，避免加舍入项时溢出；
 * 分母不大于 0 时直接返回 0。 */
static s32 ms_round_div_s32(s32 num, s32 den)
{
	if (den <= 0) return 0;
	if (num >= 0) return (num + den / 2) / den;
	return -(((-num) + den / 2) / den);
}

static u32 ms_abs_u32(s32 v)
{
	return (v < 0) ? ((u32)(-(v + 1)) + 1u) : (u32)v;
}

/* 逐位求 floor(sqrt(x))，只返回整数部分。
 * 输入是两个归一化分量的整数平方和，输入上限为双满杆 2 × 32768² = 2^31，
 * 因此入参用 u32；开方结果与输入分量保持同一缩放，可直接当二维模长使用。 */
static u32 ms_isqrt(u32 x)
{
	u32 res = 0;
	u32 bit = 1u << 30;

	while (bit > x) bit >>= 2;
	while (bit) {
		if (x >= res + bit) {
			x -= res + bit;
			res = (res >> 1) + bit;
		} else {
			res >>= 1;
		}
		bit >>= 2;
	}
	return res;
}

static void ms_limit_stick(const int cmd[4], s32 *s_roll, s32 *s_pitch)
{
	s32 roll = cmd[3];
	s32 pitch = cmd[2];
	u32 m2;
	u32 mag;

	if (roll > MOTOR_STICK_MAX) roll = MOTOR_STICK_MAX;
	else if (roll < -MOTOR_STICK_MAX) roll = -MOTOR_STICK_MAX;
	if (pitch > MOTOR_STICK_MAX) pitch = MOTOR_STICK_MAX;
	else if (pitch < -MOTOR_STICK_MAX) pitch = -MOTOR_STICK_MAX;

	// 先把原始杆量限到满杆 ±307，再线性换算成归一化杆量：满杆 32768，
	// 中位 0。满杆值超出 s16，分量必须用 s32 保存。
	*s_roll = ms_round_div_s32(roll * MS_Q15_ONE, MOTOR_STICK_MAX);
	*s_pitch = ms_round_div_s32(pitch * MS_Q15_ONE, MOTOR_STICK_MAX);
	// 双满杆时每轴 32768，平方和正好 2^31，必须用 u32 承载，不能用 s32。
	{
		u32 ar = ms_abs_u32(*s_roll);
		u32 ap = ms_abs_u32(*s_pitch);

		m2 = ar * ar + ap * ap;
	}
	if (m2 <= (u32)MS_Q15_ONE * (u32)MS_Q15_ONE) {
		return;
	}
	// 斜打超过单位圆：按模长等比缩放，方向不变；零向量不进入除法。
	mag = ms_isqrt(m2);
	if (mag == 0) return;
	*s_roll = ms_round_div_s32(*s_roll * MS_Q15_ONE, (s32)mag);
	*s_pitch = ms_round_div_s32(*s_pitch * MS_Q15_ONE, (s32)mag);
}

static void ms_output_zero(ManualSetpointOutput *out, u8 mode)
{
	out->valid = 0;
	out->mode = mode;
	out->attitude_valid = 0;
	out->yaw_lock_valid = 0;
	out->z_ref_valid = 0;
	out->vz_valid = 0;
	out->roll_deg100 = 0;
	out->pitch_deg100 = 0;
	out->T_d_q16 = 0;
	out->yaw_deg100 = 0;
	out->yaw_rate_d_q10 = 0;
	out->vz_d_q16 = 0;
	out->z_ref_q16 = 0;
}

void ManualSetpoint_Init(ManualSetpointState *s)
{
	s->last_mode = 0xFFu;
	s->yaw_ref_valid = 0;
	s->yaw_lock_valid = 0;
	s->alt_hold_valid = 0;
	s->alt_entry_wait = 0;
	s->alt_entry_protect = 0;
	s->yaw_deg100 = 0;
	s->z_ref_q16 = 0;

}

void ManualSetpoint_Update(ManualSetpointState *s, u8 mode,
						   const int cmd[4], u8 rc_valid,
						   const euler_q_t *att, u8 att_valid,
						   s32 h_q16, s32 v_up_q16, u8 vert_valid,
						   ManualSetpointOutput *out)
{
	u8 center;
	s32 yaw_est;
	s32 yaw_rate;
	s32 s_roll, s_pitch;
	s32 thr_cmd, yaw_cmd;

	if (!out) return;
	ms_output_zero(out, mode);
	if (!s) return;
	// 杆量限幅只做在输入端：油门/偏航先限到满杆 ±307；横滚/俯仰后面
	// 还要按二维单位圆共同缩放，避免斜打双满杆时倾斜角超过上限。
	thr_cmd = cmd[0];
	if (thr_cmd > MOTOR_STICK_MAX) thr_cmd = MOTOR_STICK_MAX;
	else if (thr_cmd < -MOTOR_STICK_MAX) thr_cmd = -MOTOR_STICK_MAX;
	yaw_cmd = cmd[1];
	if (yaw_cmd > MOTOR_STICK_MAX) yaw_cmd = MOTOR_STICK_MAX;
	else if (yaw_cmd < -MOTOR_STICK_MAX) yaw_cmd = -MOTOR_STICK_MAX;
	center = (thr_cmd >= -FLIGHT_ALT_STICK_DEADBAND
			  && thr_cmd <= FLIGHT_ALT_STICK_DEADBAND) ? 1u : 0u;

	// 模式切换：旧航向参考、锁存航向和锁高全部作废，下一有效拍从估计重建。
	// 切入 Altitude 时还要标记"等待首个有效垂向估计"，并根据切入瞬间油门
	// 是否离中设置入口保护，防止刚切入就被杆量垂速打断锁高。
	if (s->last_mode != mode) {
		s->last_mode = mode;
		s->yaw_ref_valid = 0;
		s->yaw_lock_valid = 0;
		s->alt_hold_valid = 0;
		s->z_ref_q16 = 0;
		s->alt_entry_wait = 0;
		s->alt_entry_protect = 0;
		if (mode == FLIGHT_MODE_ALTITUDE) {
			// K3 切入 Altitude 后等首个有效垂向估计立即锁高。
			s->alt_entry_wait = 1;
			// 切入时油门已离中：首次回中前优先保持切入锁高。
			s->alt_entry_protect = center ? 0u : 1u;
		}
	}

	if (!rc_valid || !att_valid || !att || !att->ready) {
		// 失联、遥控无效或姿态无效：输出 valid=0，作废旧航向、锁高和入口状态。
		// Altitude 下重新置“等待首个有效垂向估计”，恢复后按新一轮切入锁高，
		// 不复用失效前的参考；油门若仍离中，继续保持入口保护。
		s->yaw_ref_valid = 0;
		s->yaw_lock_valid = 0;
		s->alt_hold_valid = 0;
		s->z_ref_q16 = 0;
		s->alt_entry_wait = (mode == FLIGHT_MODE_ALTITUDE) ? 1u : 0u;
		s->alt_entry_protect = (mode == FLIGHT_MODE_ALTITUDE && !center)
							   ? 1u : 0u;
		return;
	}

	// ψ_d 是用于构造姿态给定的航向。打杆时每拍取当前估计航向 ψ_est，
	// 回中后保持锁存值。同时输出绕 NED 向下轴的偏航角速度给定
	// ν_d = ν_max × 偏航杆量 / 满杆量；ν_max 为满杆角速度，当前配置 3 rad/s。
	// 这里只给角速度、不积分航向，所以回中后不会追赶打杆期间少转的角度。
	yaw_est = (yaw_cmd || !s->yaw_lock_valid || !s->yaw_ref_valid)
		? Euler_GetYawDeg100(att) : s->yaw_deg100;
	yaw_rate = (yaw_cmd * MS_YAW_RATE_Q10) / MOTOR_STICK_MAX;

	if (!s->yaw_ref_valid) {
		// 新参考从当拍估计航向开始，不追赶旧航向。
		s->yaw_deg100 = yaw_est;
		s->yaw_ref_valid = 1;
		s->yaw_lock_valid = 0;
	}

	if (yaw_rate != 0) {
		// 打杆：解除固定航向，每拍使用当拍估计航向。
		s->yaw_lock_valid = 0;
		s->yaw_deg100 = yaw_est;
	} else if (!s->yaw_lock_valid) {
		// 回中首个有效姿态拍：锁存当拍估计航向，之后保持。
		s->yaw_deg100 = yaw_est;
		s->yaw_lock_valid = 1;
	}
	// 已锁定时 yaw_deg100 保持不变；外扰由后续航向外环纠回。

	out->valid = 1;
	out->attitude_valid = 1;
	out->yaw_lock_valid = s->yaw_lock_valid;
	out->yaw_deg100 = s->yaw_deg100;
	out->yaw_rate_d_q10 = yaw_rate;

	ms_limit_stick(cmd, &s_roll, &s_pitch);

	// 单位圆限幅后映射到角度，前推对应机头下俯。
	out->roll_deg100 = ms_round_div_s32(s_roll * MS_TILT_DEG100, MS_Q15_ONE);
	out->pitch_deg100 = ms_round_div_s32(-s_pitch * MS_TILT_DEG100, MS_Q15_ONE);
	if (mode == FLIGHT_MODE_STABILIZED) {
		out->T_d_q16 = MotorMixer_ManualThrustQ16(thr_cmd);
		return;
	}

	/* Altitude 垂向给定按锁高状态分四种情况：
	 *   1) K3 切入后的首个有效垂向估计拍立即锁存 z_ref=-h，不等待升降速度归零；
	 *   2) 离中切入时，首次回中前保持入口保护，只维持切入时的锁高；
	 *   3) 正常杆量控垂速后回中，当拍立即锁存当拍有效高度；
	 *   4) 正常离中才清除锁高，改由油门杆给出目标垂速 v_D,d。
	 * 锁高时 v_D,d=0 是前馈，后续高度环用 z_ref-z 生成目标垂速。
	 */
	if (s->alt_entry_wait) {
		// 等待锁高期间目标垂速先给 0，相当于要求保持当前高度；
		// 高度参考一旦有效，高度环会自行生成修正量。
		out->vz_d_q16 = 0;
		out->vz_valid = 1;
		if (vert_valid) {
			// 首个有效高度：立即锁存，正在上升还是下降都不等待。
			// 高度为最小有符号值时不能取反，本拍保持等待，下一拍重试。
			if (h_q16 == MS_S32_MIN) {
				s->alt_hold_valid = 0;
				s->z_ref_q16 = 0;
			} else {
				s->z_ref_q16 = -h_q16;
				s->alt_hold_valid = 1;
				s->alt_entry_wait = 0;
				out->z_ref_q16 = s->z_ref_q16;
				out->z_ref_valid = 1;
			}
		}
		if (center) {
			// 第一次回中只解除入口保护，高度参考不变。
			s->alt_entry_protect = 0;
		}
		return;
	}

	if (s->alt_entry_protect) {
		// 离中切入后优先保持高度；首次回中前不进入杆量控垂速，
		// 避免刚切入 Altitude 就被仍离中的油门杆拉走。
		if (!vert_valid) {
			// 垂向估计失效：旧锁高作废，回到等待状态，恢复后重新锁存。
			s->alt_hold_valid = 0;
			s->z_ref_q16 = 0;
			s->alt_entry_wait = 1;
		}
		out->vz_d_q16 = 0;
		out->vz_valid = 1;
		if (s->alt_hold_valid) {
			out->z_ref_q16 = s->z_ref_q16;
			out->z_ref_valid = 1;
		}
		if (center) s->alt_entry_protect = 0;
		return;
	}

	if (center) {
		// 正常回中：若此前离中已清除参考，当拍有效高度立即锁存；
		// 若已有参考（例如 K3 切入后尚未离中），保持原锁存高度，
		// 避免回中动作把高度参考改成当前高度。
		out->vz_d_q16 = 0;
		out->vz_valid = 1;
		if (!vert_valid) {
			s->alt_hold_valid = 0;
			s->z_ref_q16 = 0;
		} else if (!s->alt_hold_valid) {
			// 最小有符号高度不能取反；保持无锁高，恢复可表示高度后重锁。
			if (h_q16 == MS_S32_MIN) {
				s->z_ref_q16 = 0;
				s->alt_hold_valid = 0;
			} else {
				s->z_ref_q16 = -h_q16;
				s->alt_hold_valid = 1;
			}
		}
		if (s->alt_hold_valid) {
			out->z_ref_q16 = s->z_ref_q16;
			out->z_ref_valid = 1;
		}
	} else {
		s32 dead = FLIGHT_ALT_STICK_DEADBAND;
		s32 span = MOTOR_STICK_MAX - dead;

		// 离中立即清除锁高。令 u = 油门杆量，d = 死区（30），S = 满杆量（307）。
		// u > d 时，v_D,d = -v_up,max × (u - d) / (S - d)；
		// u < -d 时，v_D,d = v_down,max × (-u - d) / (S - d)。
		// 两侧都从死区边缘的 0 连续增大。NED 下 v_D 正为下降：
		// 上推油门得到负值（上升），下拉得到正值（下降），与摇杆方向一致。
		s->alt_hold_valid = 0;
		s->z_ref_q16 = 0;
		if (span <= 0) span = 1;
		if (thr_cmd > dead) {
			// 杆量已限 ±307；满杆速度只作为映射系数，输出不再夹目标垂速。
			out->vz_d_q16 = -((thr_cmd - dead) * MS_ALT_VZ_UP_Q16)
							/ span;
		} else {
			out->vz_d_q16 = ((-thr_cmd - dead) * MS_ALT_VZ_DOWN_Q16)
							/ span;
		}
		out->vz_valid = 1;
	}
}
