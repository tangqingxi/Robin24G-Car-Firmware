#include "FlightConfig.h"
#include "VerticalControl.h"
#include "FlightTuning.h"
#include "MotorMixer.h"
#include "UserUart.h"

#define VC_TELEM_TICKS \
	((u32)C_VERTICAL_TELEM_MS * FLIGHT_TICKS_PER_MS)

#define VC_FLAG_ARMED  0x01u
#define VC_FLAG_RC     0x02u
#define VC_FLAG_ATT    0x04u
#define VC_FLAG_BARO   0x08u

/* 垂向控制状态。内部统一使用 NED（向下为正）：
 *   s_z_ref_ned       中位定高锁存的目标高度；
 *   s_target_vz_ned_q16 当前目标垂速；
 *   s_base_pwm        当前实际总油门对应的基础 PWM；
 *   pwm/trim 余数保持 Q8，避免小修正每次都被整数取整吞掉。 */
static s32 s_z_ref_ned;
static s32 s_target_vz_ned_q16;
static s32 s_base_pwm;
static u8 s_limit_flags;
static s32 s_vz_target_rem;
static s32 s_pwm_rem;
static s32 s_trim_q8;
static s32 s_vz_i_q16;
static s32 s_vz_i_rem;
/* 1=油门在中位死区内，按高度定高；0=离中，按杆量控垂速。 */
static u8 s_center_mode;

#define VC_TRIM_Q8_PER_UNIT  256
/* Q8 PWM 换算分母：C_VERTICAL_PWM_SCALE/256 取整。 */
#define VC_PWM_SCALE_Q8      (C_VERTICAL_PWM_SCALE / 256)

/* 速度上限按 mm/s 配置，这里换成 Q16 m/s，四舍五入。 */
#define VC_STICK_VZ_UP_Q16 \
	((s32)(((s32)C_VERTICAL_STICK_VZ_UP_MM_S * 65536 + 500) / 1000))
#define VC_STICK_VZ_DOWN_Q16 \
	((s32)(((s32)C_VERTICAL_STICK_VZ_DOWN_MM_S * 65536 + 500) / 1000))

/* 高度安全限幅：单边 10 m，远大于本机行程，只用于避免极端差分溢出。 */
#define VC_HEIGHT_SAFE_Q16  (10 * 65536)

static s32 vc_clamp_thr(s32 v)
{
	if (v > C_VERTICAL_OUT_LIMIT) return C_VERTICAL_OUT_LIMIT;
	if (v < -C_VERTICAL_OUT_LIMIT) return -C_VERTICAL_OUT_LIMIT;
	return v;
}

static s32 vc_clamp_s32(s32 v, s32 lim)
{
	if (v > lim) return lim;
	if (v < -lim) return -lim;
	return v;
}

/* 清空控制积分和定点余数；切入、退出和故障交回时使用。 */
static void vc_reset_state(void)
{
	s_z_ref_ned = 0;
	s_target_vz_ned_q16 = 0;
	s_base_pwm = 0;
	s_limit_flags = 0;
	s_vz_target_rem = 0;
	s_pwm_rem = 0;
	s_trim_q8 = 0;
	s_vz_i_q16 = 0;
	s_vz_i_rem = 0;
	s_center_mode = 0;
}

static void vc_exit_mode(VerticalControl *a, u8 reason)
{
	a->mode = VERTICAL_OFF;
	a->exit_reason = reason;
	a->trim = 0;
	a->exit_count++;
	a->event = VERTICAL_EVENT_DISARM_EXIT;
	vc_reset_state();
}

/* 离中杆量映射：死区边缘为 0，满杆为配置上限；返回 NED 目标垂速。
 * 只由调用方在杆量超出死区后调用。 */
static s32 vc_stick_target_vz_ned(s32 thr)
{
	s32 dead = C_VERTICAL_STICK_CENTER_DEADBAND;
	s32 span = MOTOR_STICK_MAX - dead;
	s32 target;

	if (span <= 0) span = 1;
	if (thr > dead) {
		target = -((thr - dead) * VC_STICK_VZ_UP_Q16) / span;
		if (target < -VC_STICK_VZ_UP_Q16) target = -VC_STICK_VZ_UP_Q16;
	} else if (thr < -dead) {
		target = ((-thr - dead) * VC_STICK_VZ_DOWN_Q16) / span;
		if (target > VC_STICK_VZ_DOWN_Q16) target = VC_STICK_VZ_DOWN_Q16;
	} else {
		target = 0;
	}
	return target;
}

/* 切入初始化：基础油门由上一拍请求总推力反解，当前手动杆只决定目标
 * 垂速/是否中位；首拍 trim=0。按当拍 P 项反推积分，使首个控制拍的
 * P+I=0，避免把切入 P 修正重复叠加到总油门上。 */
static void vc_entry_track(VerticalControl *a, s32 h_q16, s32 vz_q16,
						   s32 manual, s32 prev_total_q16)
{
	s32 dead = C_VERTICAL_STICK_CENTER_DEADBAND;
	s32 vz_ned = -vc_clamp_s32(vz_q16, 5 * 65536);
	s32 target;
	s32 p_term;
	u8 center = (manual >= -dead && manual <= dead) ? 1u : 0u;
	s32 thr_q8 = MotorMixer_ThrottleQ8FromTotalQ16(prev_total_q16);

	s_center_mode = 0;  // 首个控制拍再按中位沿锁高
	s_z_ref_ned = -vc_clamp_s32(h_q16, VC_HEIGHT_SAFE_Q16);
	a->target_h_q16 = h_q16;
	// 基础油门取上一拍总推力的等效值，四舍五入到 1 个杆量单位。
	a->base_throttle = (thr_q8 >= 0)
		? ((thr_q8 + 128) / 256)
		: -(((-thr_q8) + 128) / 256);
	a->trim = 0;
	// 修正线性化基准用正式总推力映射，不再用旧油门→PWM 曲线。
	s_base_pwm = MotorMixer_CommonPwmFromTotalQ16(
		MotorMixer_ManualThrustQ16(a->base_throttle));
	if (s_base_pwm < MOTOR_PWM_MIN_RUN) {
		s_base_pwm = MOTOR_PWM_MIN_RUN;
	}
	s_limit_flags = center ? 0u : 0x40u;
	s_vz_target_rem = 0;
	s_pwm_rem = 0;
	s_trim_q8 = 0;

	target = center ? 0 : vc_stick_target_vz_ned(manual);
	s_target_vz_ned_q16 = target;
	p_term = vc_clamp_s32((target - vz_ned) * C_VERTICAL_VZ_P,
						  C_VERTICAL_ACC_LIMIT_Q16);
	s_vz_i_q16 = -p_term;
	s_vz_i_rem = 0;
}

/* Q16 米对称舍入成整毫米；先拆整数和小数，避免 q16 * 1000 溢出。 */
static s32 vc_q16_to_mm(s32 q16)
{
	s32 whole = q16 / 65536;
	s32 frac = q16 % 65536;
	s32 frac_mm;

	if (frac < 0) {
		u32 mag = (u32)(-(frac + 1)) + 1u;

		frac_mm = -(s32)((mag * 1000u + 32768u) / 65536u);
	} else {
		frac_mm = (s32)(((u32)frac * 1000u + 32768u) / 65536u);
	}
	return whole * 1000 + frac_mm;
}

static char *vc_put_str(char *p, const char *s)
{
	while (*s) *p++ = *s++;
	return p;
}

static char *vc_put_u32(char *p, u32 v)
{
	char tmp[10];
	u8 n = 0;

	if (!v) {
		*p++ = '0';
		return p;
	}
	while (v && n < sizeof(tmp)) {
		tmp[n++] = (char)('0' + v % 10u);
		v /= 10u;
	}
	while (n) *p++ = tmp[--n];
	return p;
}

static char *vc_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return vc_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return vc_put_u32(p, (u32)v);
}

static char *vc_put_hex32(char *p, u32 v)
{
	static const char hex[] = "0123456789ABCDEF";
	s8 i;

	for (i = 7; i >= 0; i--) *p++ = hex[(v >> (i * 4)) & 0x0Fu];
	return p;
}

/* K6 诊断帧：可核对模式、锁存高度、目标垂速、修正量、请求油门和
 * 四路实际 PWM。字段顺序与 COM14 CSV 解析保持一致。 */
static u8 vc_send(VerticalControl *a, u32 now)
{
#ifdef FLIGHT_HOST_TEST
	char host_frame[128];
	char *frame = host_frame;
#else
	/* 串口空闲时直接在 DMA 缓冲区组帧，为滑动窗口省出静态 RAM。 */
	char *frame = (char *)UartIdleTxBuffer();
	if (!frame) return 0;
#endif
	char *p = vc_put_str(frame, "K6,");

	p = vc_put_hex32(p, now);
	*p++ = ',';
	p = vc_put_u32(p, a->emit_seq);
	*p++ = ',';
	p = vc_put_u32(p, a->mode);
	*p++ = ',';
	p = vc_put_u32(p, a->exit_reason);
	*p++ = ',';
	p = vc_put_u32(p, a->reject_reason);
	*p++ = ',';
	p = vc_put_u32(p, a->flags);
	*p++ = ',';
	p = vc_put_s32(p, vc_q16_to_mm(a->target_h_q16));
	*p++ = ',';
	// 内部为 NED，输出前转成向上为正，与 B6 一致。
	p = vc_put_s32(p, vc_q16_to_mm(-s_target_vz_ned_q16));
	*p++ = ',';
	p = vc_put_s32(p, vc_q16_to_mm(a->last_h_q16));
	*p++ = ',';
	p = vc_put_s32(p, vc_q16_to_mm(a->last_vz_q16));
	*p++ = ',';
	p = vc_put_s32(p, a->trim);
	*p++ = ',';
	p = vc_put_s32(p, a->base_throttle);
	*p++ = ',';
	// 基础 PWM 用正式总推力映射反解；总请求油门见 req_thr。
	p = vc_put_s32(p, MotorMixer_CommonPwmFromTotalQ16(
		MotorMixer_ManualThrustQ16(a->base_throttle)));
	*p++ = ',';
	p = vc_put_s32(p, a->req_throttle);
	*p++ = ',';
	p = vc_put_u32(p, s_limit_flags);
	*p++ = ',';
	// hover_pwm 记录基础 PWM（正式总推力映射），offset 固定 0，保留列数。
	p = vc_put_s32(p, MotorMixer_CommonPwmFromTotalQ16(
		MotorMixer_ManualThrustQ16(a->base_throttle)));
	*p++ = ',';
	p = vc_put_s32(p, 0);
	for (u8 i = 0; i < 4; i++) {
		*p++ = ',';
		p = vc_put_u32(p, a->pwm[i]);
	}
	*p++ = '\n';
	return UartTrySend((unsigned char *)frame, (unsigned char)(p - frame));
}

void VerticalControl_Init(VerticalControl *a)
{
	a->mode = VERTICAL_OFF;
	a->exit_reason = VERTICAL_EXIT_NONE;
	a->reject_reason = 0;
	a->flags = 0;
	a->target_h_q16 = 0;
	a->base_throttle = 0;
	a->trim = 0;
	a->last_h_q16 = 0;
	a->last_vz_q16 = 0;
	a->return_out = 0;
	a->req_throttle = 0;
	a->key_count = 0;
	a->enter_count = 0;
	a->exit_count = 0;
	a->reject_count = 0;
	a->emit_tick = 0;
	a->emit_seq = 0;
	a->pending = 0;
	a->event = VERTICAL_EVENT_NONE;
	for (u8 i = 0; i < 4; i++) a->pwm[i] = 0;
	vc_reset_state();
}

s32 VerticalControl_Update(VerticalControl *a, u8 key_press, u8 armed, u8 rc_valid,
				  u8 att_ready, u8 baro_ok, s32 h_q16, s32 vz_q16,
				  s32 manual_throttle, s32 prev_total_q16)
{
	a->last_h_q16 = h_q16;
	a->last_vz_q16 = vz_q16;
	a->flags = (armed ? VC_FLAG_ARMED : 0u)
		| (rc_valid ? VC_FLAG_RC : 0u)
		| (att_ready ? VC_FLAG_ATT : 0u)
		| (baro_ok ? VC_FLAG_BARO : 0u);

	if (key_press) {
		a->key_count++;
		if (a->mode == VERTICAL_ACTIVE) {
			// 第二次按键：立即停止修正，从当前输出平滑交回手动。
			a->return_out = vc_clamp_thr(a->base_throttle + a->trim);
			a->mode = VERTICAL_RETURN;
			a->exit_reason = VERTICAL_EXIT_SECOND_KEY;
			a->exit_count++;
			a->event = VERTICAL_EVENT_KEY_EXIT;
			a->trim = 0;
			vc_reset_state();
			a->req_throttle = a->return_out;
			return a->return_out;
		}
		if (a->mode == VERTICAL_RETURN) {
			// 交回过程中重复按键不再触发。
			a->req_throttle = a->return_out;
			return a->return_out;
		}
		if (!armed) {
			a->reject_reason = VERTICAL_REJECT_NOT_ARMED;
		} else if (!rc_valid) {
			a->reject_reason = VERTICAL_REJECT_RC;
		} else if (!att_ready) {
			a->reject_reason = VERTICAL_REJECT_ATT;
		} else if (!baro_ok) {
			a->reject_reason = VERTICAL_REJECT_BARO;
		} else {
			// 同一控制拍锁存当前滤波高度：基础推力继承上一拍请求总推力，
			// 当前手动杆只参与目标垂速；首拍 trim=0。
			a->mode = VERTICAL_ACTIVE;
			a->exit_reason = VERTICAL_EXIT_NONE;
			a->reject_reason = 0;
			a->target_h_q16 = h_q16;
			a->trim = 0;
			vc_reset_state();
			vc_entry_track(a, h_q16, vz_q16, manual_throttle,
						   prev_total_q16);
			a->enter_count++;
			a->event = VERTICAL_EVENT_ENTRY;
			a->req_throttle = vc_clamp_thr(a->base_throttle);
			return a->req_throttle;
		}
		a->reject_count++;
		a->req_throttle = vc_clamp_thr(manual_throttle);
		return a->req_throttle;
	}

	if (a->mode == VERTICAL_RETURN) {
		if (!armed) {
			vc_exit_mode(a, VERTICAL_EXIT_DISARMED);
			a->req_throttle = vc_clamp_thr(manual_throttle);
			return a->req_throttle;
		}
		// 只处理油门连续性：每拍最多走 RETURN_STEP 个推力单位。
		if (manual_throttle > a->return_out + C_VERTICAL_RETURN_STEP) {
			a->return_out += C_VERTICAL_RETURN_STEP;
		} else if (manual_throttle < a->return_out - C_VERTICAL_RETURN_STEP) {
			a->return_out -= C_VERTICAL_RETURN_STEP;
		} else {
			a->return_out = manual_throttle;
			a->mode = VERTICAL_OFF;
		}
		a->req_throttle = vc_clamp_thr(a->return_out);
		return a->req_throttle;
	}

	if (a->mode != VERTICAL_ACTIVE) {
		a->req_throttle = vc_clamp_thr(manual_throttle);
		return a->req_throttle;
	}
	if (!armed) {
		vc_exit_mode(a, VERTICAL_EXIT_DISARMED);
		a->req_throttle = vc_clamp_thr(manual_throttle);
		return a->req_throttle;
	}
	if (!baro_ok) {
		// 气压失效立即停止修正，并平滑交回手动；急停/失联仍由安全层先停机。
		a->return_out = vc_clamp_thr(a->base_throttle + a->trim);
		a->mode = VERTICAL_RETURN;
		a->exit_reason = VERTICAL_EXIT_BARO_INVALID;
		a->exit_count++;
		a->event = VERTICAL_EVENT_BARO_EXIT;
		a->trim = 0;
		vc_reset_state();
		a->req_throttle = a->return_out;
		return a->return_out;
	}

	{
		s32 z_ned;
		s32 vz_ned;
		s32 e_z;
		s32 vz_err_ned;
		s32 integral_q16;
		s32 a_cmd_ned;
		s32 pwm_num;
		s32 pwm_corr_q8;
		s32 pwm_gain;
		s32 base_thrust_q16;
		s32 trim_target_q8;
		s32 trim_limit_q8;
		s32 trim_limit;
		s32 trim_step_q8;
		s32 out;
		u8 rate_limited = 0;

		s_target_vz_ned_q16 = 0;
		s_limit_flags = 0;
		// 修正上限放宽到内部输出限幅；实际可用行程仍由 MotorMixer
		// 和 FlightSafety 约束。
		trim_limit = C_VERTICAL_OUT_LIMIT;

		// 气压估计向上为正；控制器入口统一转换成 NED（向下为正）。
		z_ned = -vc_clamp_s32(h_q16, VC_HEIGHT_SAFE_Q16);
		vz_ned = -vc_clamp_s32(vz_q16, 5 * 65536);

		{
			// 中位定高/离中控垂速：只在进入中位的切换沿锁存一次高度，
			// 离中时高度误差不参与目标垂速。积分状态不在这里重置。
			s32 dead = C_VERTICAL_STICK_CENTER_DEADBAND;
			u8 center = (manual_throttle >= -dead
						 && manual_throttle <= dead) ? 1u : 0u;

			if (center && !s_center_mode) {
				s_z_ref_ned = -vc_clamp_s32(h_q16, VC_HEIGHT_SAFE_Q16);
				a->target_h_q16 = h_q16;
				s_center_mode = 1;
				s_vz_target_rem = 0;
			} else if (!center && s_center_mode) {
				s_center_mode = 0;
				s_vz_target_rem = 0;
			}
		}
		e_z = s_z_ref_ned - z_ned;

		if (!s_center_mode) {
			// 离中：绕过高度外环，杆量直接映射到目标垂速；
			// 死区边缘为 0，满杆为配置的升/降上限。
			s_target_vz_ned_q16 = vc_stick_target_vz_ned(manual_throttle);
			s_limit_flags |= 0x40u;
		} else {
			// 中位定高：目标垂速 = 高度 P × 高度误差，直接送入垂速 PI；
			// 杆量分支的 0.50/0.25 m/s 上限不作用于这里。
			// e_z 最大约 ±20 m，直接 e_z*H_P 会超过 s32；拆成整米和
			// Q16 小数两部分计算。
			s32 whole = e_z / 65536;
			s32 frac = e_z % 65536;
			s32 frac_prod = frac * C_VERTICAL_HEIGHT_P_Q16 + s_vz_target_rem;

			s_target_vz_ned_q16 = whole * C_VERTICAL_HEIGHT_P_Q16
								  + frac_prod / 65536;
			s_vz_target_rem = frac_prod % 65536;
		}

		// 修正线性化基准取当前请求总推力对应的共同 PWM；与正式混控
		// 的 T/4 开方路径一致，不再使用旧油门→PWM 曲线。
		base_thrust_q16 = MotorMixer_ManualThrustQ16(
			a->base_throttle + a->trim);
		s_base_pwm = MotorMixer_CommonPwmFromTotalQ16(base_thrust_q16);
		// 线性化增益在零推力时用最小运行 PWM 兜底，避免失去向上控制权限；
		// 但目标推力从实际 base 推力起算，不能凭空加推力。
		pwm_gain = s_base_pwm;
		if (pwm_gain < MOTOR_PWM_MIN_RUN) {
			pwm_gain = MOTOR_PWM_MIN_RUN;
		}

		// 垂速内环：vz_ref_ned − vz_ned，NED 下正为向下。
		vz_err_ned = s_target_vz_ned_q16 - vz_ned;

		integral_q16 = s_vz_i_q16;
		{
			s32 pending = s_vz_i_rem
						  + vz_err_ned * C_VERTICAL_VZ_I_NUM;
			s32 next_i = s_vz_i_q16 + pending / C_VERTICAL_VZ_I_DIV;
			s32 cur_out = a->base_throttle + a->trim;
			s32 cur_pwm = MotorMixer_CommonPwmFromTotalQ16(
				MotorMixer_ManualThrustQ16(cur_out));
			// 积分抗饱和用正式混控的实际共同 PWM 边界：T≤0 为 0，
			// 正常正值从 MOTOR_PWM_MIN_RUN 到 MOTOR_PWM_MAX。
			s32 pwm_min = MOTOR_PWM_MIN_RUN;
			s32 pwm_max = MOTOR_PWM_MAX;
			u8 add_thrust = (vz_err_ned < 0) ? 1u : 0u;
			u8 reduce_thrust = (vz_err_ned > 0) ? 1u : 0u;
			u8 frozen = 0;

			next_i = vc_clamp_s32(next_i, C_VERTICAL_I_LIMIT_Q16);
			// 抗饱和按实际可实现的 PWM 行程判断。到上限还要求加推力，
			// 或到下限还要求减推力时冻结积分及余数；误差反向时允许退回。
			if (add_thrust && cur_pwm >= pwm_max) {
				frozen = 1;
			} else if (reduce_thrust && cur_pwm <= pwm_min) {
				frozen = 1;
			}
			if (!frozen) {
				s_vz_i_q16 = next_i;
				s_vz_i_rem = pending % C_VERTICAL_VZ_I_DIV;
				integral_q16 = next_i;
			} else {
				// 冻结时控制输出继续使用冻结后的积分状态。
				integral_q16 = s_vz_i_q16;
				s_limit_flags |= 0x20u;
			}
		}
		// NED 加速度：正=向下加速，负=向上加速。
		a_cmd_ned = vz_err_ned * C_VERTICAL_VZ_P + integral_q16;
		a_cmd_ned = vc_clamp_s32(a_cmd_ned, C_VERTICAL_ACC_LIMIT_Q16);

		// 推力近似 ∝ PWM²；NED 正加速度要求减推力，所以取负号。
		// PWM 修正用 Q8 保存并跨拍累加余数。
		pwm_num = -(pwm_gain * a_cmd_ned) + s_pwm_rem;
		pwm_corr_q8 = pwm_num / VC_PWM_SCALE_Q8;
		s_pwm_rem = pwm_num % VC_PWM_SCALE_Q8;

		trim_limit_q8 = trim_limit * VC_TRIM_Q8_PER_UNIT;

		// PWM 目标先换回总推力，再按正式总推力映射反解 Q8 等效油门。
		// 这样 K3 修正和积分限位与混控使用同一条推力曲线。
		{
			s32 pwm_t_q8 = s_base_pwm * 256 + pwm_corr_q8;
			s32 pwm_min_q8 = 0;
			s32 pwm_max_q8 = MOTOR_PWM_MAX * 256;
			s32 pwm_i;
			s32 pwm_frac;
			s32 f_lo;
			s32 f_hi;
			s32 f_base;
			s32 total_target;

			if (pwm_t_q8 < pwm_min_q8) {
				pwm_t_q8 = pwm_min_q8;
				s_pwm_rem = 0;
			} else if (pwm_t_q8 > pwm_max_q8) {
				pwm_t_q8 = pwm_max_q8;
				s_pwm_rem = 0;
			}
			pwm_i = pwm_t_q8 / 256;
			pwm_frac = pwm_t_q8 % 256;
			f_lo = MotorMixer_ThrustFromPwmQ16(pwm_i);
			f_hi = MotorMixer_ThrustFromPwmQ16(pwm_i + 1);
			f_base = MotorMixer_ThrustFromPwmQ16(s_base_pwm);
			// 目标推力 = 当前基础推力 + PWM 修正带来的推力差。以实际
			// 基础推力为锚点，避免小正推力被最小运行 PWM 反解抬高，
			// 零误差时不会产生往返量化漂移。
			total_target = base_thrust_q16
						   + 4 * (f_lo + ((f_hi - f_lo) * pwm_frac) / 256
								  - f_base);
			trim_target_q8 = MotorMixer_ThrottleQ8FromTotalQ16(total_target)
							 - a->base_throttle * VC_TRIM_Q8_PER_UNIT;
		}
		if (trim_target_q8 > trim_limit_q8) {
			trim_target_q8 = trim_limit_q8;
		} else if (trim_target_q8 < -trim_limit_q8) {
			trim_target_q8 = -trim_limit_q8;
		}

		// 修正变化率限制：每拍朝目标最多走 TRIM_STEP 个杆量单位。
		trim_step_q8 = C_VERTICAL_TRIM_STEP * VC_TRIM_Q8_PER_UNIT;
		if (trim_target_q8 > s_trim_q8 + trim_step_q8) {
			s_trim_q8 += trim_step_q8;
			rate_limited = 1;
		} else if (trim_target_q8 < s_trim_q8 - trim_step_q8) {
			s_trim_q8 -= trim_step_q8;
			rate_limited = 1;
		} else {
			s_trim_q8 = trim_target_q8;
		}
		// s_trim_q8 是速率限制后的 Q8 修正本身；输出整数杆量直接取整，
		// 不能每拍再把同一份小数余数累加，否则小目标会缓慢漂移。
		a->trim = s_trim_q8 / VC_TRIM_Q8_PER_UNIT;
		if (a->trim > trim_limit) {
			a->trim = trim_limit;
		} else if (a->trim < -trim_limit) {
			a->trim = -trim_limit;
		}
		if (rate_limited) s_limit_flags |= 0x08u;
		if (a->trim >= trim_limit || a->trim <= -trim_limit) {
			s_limit_flags |= 0x04u;
		}

		out = a->base_throttle + a->trim;
		if (out > C_VERTICAL_OUT_LIMIT) {
			out = C_VERTICAL_OUT_LIMIT;
			s_limit_flags |= 0x10u;
		} else if (out < -C_VERTICAL_OUT_LIMIT) {
			out = -C_VERTICAL_OUT_LIMIT;
			s_limit_flags |= 0x10u;
		}
		a->req_throttle = out;
		return out;
	}
}

void VerticalControl_Service(VerticalControl *a, u32 now, const u16 pwm[4])
{
	u8 i;

	for (i = 0; i < 4; i++) a->pwm[i] = pwm[i];

	// 到发送周期后保留一条待发帧；串口忙时下一拍继续尝试。
	if (!a->pending && (u32)(now - a->emit_tick) >= VC_TELEM_TICKS) {
		a->emit_tick = now;
		a->emit_seq++;
		a->pending = 1;
	}
	if (a->pending && uart_send_end) {
		if (vc_send(a, now)) a->pending = 0;
	}
}

s32 VerticalControl_GetTargetVzUpQ16(const VerticalControl *a)
{
	(void)a;
	// 内部 NED 向下为正，诊断和界面统一转成向上为正。
	return -s_target_vz_ned_q16;
}

u8 VerticalControl_GetLimitFlags(const VerticalControl *a)
{
	(void)a;
	return s_limit_flags;
}

s32 VerticalControl_GetVzIntegralQ16(const VerticalControl *a)
{
	(void)a;
	// 内部 NED 加速度积分，测试用它核对积分方向和抗饱和冻结。
	return s_vz_i_q16;
}

u8 VerticalControl_TakeEvent(VerticalControl *a)
{
	u8 e = a->event;

	a->event = VERTICAL_EVENT_NONE;
	return e;
}

