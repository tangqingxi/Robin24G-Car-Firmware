#include "FlightConfig.h"

#if C_BARO64_K3_ANY
#include "K3Hold.h"
#include "FlightTuning.h"
#include "MotorMixer.h"
#include "UserUart.h"

#define K3_TELEM_TICKS \
	((u32)C_K3_HOLD_TELEM_MS * FLIGHT_TICKS_PER_MS)

#define K3_FLAG_ARMED  0x01u
#define K3_FLAG_RC     0x02u
#define K3_FLAG_ATT    0x04u
#define K3_FLAG_BARO   0x08u

/* K6 帧放在静态区，避免在控制拍末尾再占用大块栈。
 * 串级候选字段更多，帧缓冲相应放大。 */
#if C_BARO64_K3_CASCADE_ANY
static char s_frame[128];

/* 串级候选的控制状态，内部统一使用 NED（向下为正）：
 *   z_ref_ned    切入时锁存的目标高度；
 *   target_vz_ned 高度外环给出的目标垂速；
 *   pwm/trim 余数保持 Q8，避免小修正每次都被整数取整吞掉。 */
static s32 s_z_ref_ned;
static s32 s_target_vz_ned_q16;
static s32 s_base_pwm;
static u8 s_limit_flags;
static s32 s_vz_target_rem;
static s32 s_pwm_rem;
static s32 s_trim_rem;
static s32 s_trim_q8;
static s32 s_trim_out_rem;
static s32 s_vz_i_q16;
static s32 s_vz_i_rem;

#if C_BARO64_K3_CASCADE_HOVER166
/* 新版 K3：中位定高/离中杆量控垂速。s_center_mode 只在切换沿锁高。 */
static u8 s_center_mode;
#endif

#define K3_TRIM_Q8_PER_UNIT  256
/* Q8 PWM 换算分母：1285816/256 取整，约 2g 的 Q16 表示的 1/256。 */
#define K3_PWM_SCALE_Q8      (C_K3_HOLD_PWM_SCALE / 256)

/* 仅离线回放对比用：=1 时悬停路径恢复旧 ±40 杆量限幅，并按修正量
 * 参与积分冻结；生产构建保持 0，使用当前去限幅逻辑。 */
#ifndef C_K3_HOLD_HOVER_LEGACY_LIMIT
#define C_K3_HOLD_HOVER_LEGACY_LIMIT 0
#endif

/* 速度上限按 mm/s 配置，这里换成 Q16 m/s，四舍五入。 */
#define K3_VZ_UP_Q16 \
	((s32)(((s32)C_K3_HOLD_VZ_UP_MM_S * 65536 + 500) / 1000))
#define K3_VZ_DOWN_Q16 \
	((s32)(((s32)C_K3_HOLD_VZ_DOWN_MM_S * 65536 + 500) / 1000))

/* 高度安全限幅：单边 10 m，远大于本机行程，只用于避免极端差分溢出。 */
#define K3_HEIGHT_SAFE_Q16  (10 * 65536)
#else
static char s_frame[96];
#endif

static s32 k3_clamp_thr(s32 v)
{
	if (v > C_K3_HOLD_OUT_LIMIT) return C_K3_HOLD_OUT_LIMIT;
	if (v < -C_K3_HOLD_OUT_LIMIT) return -C_K3_HOLD_OUT_LIMIT;
	return v;
}

static void k3_exit_mode(K3Hold *a, u8 reason)
{
	a->mode = K3_HOLD_OFF;
	a->exit_reason = reason;
	a->trim = 0;
	a->exit_count++;
#if C_BARO64_K3_CASCADE_ANY
	s_z_ref_ned = 0;
	s_target_vz_ned_q16 = 0;
	s_base_pwm = 0;
	s_limit_flags = 0;
	s_vz_target_rem = 0;
	s_pwm_rem = 0;
	s_trim_rem = 0;
	s_trim_q8 = 0;
	s_trim_out_rem = 0;
	s_vz_i_q16 = 0;
	s_vz_i_rem = 0;
#endif
}

#if C_BARO64_K3_CASCADE_ANY
static s32 k3_clamp_s32(s32 v, s32 lim)
{
	if (v > lim) return lim;
	if (v < -lim) return -lim;
	return v;
}

#if C_BARO64_K3_CASCADE_HOVER166
/* 杆量控垂速目标，正数 mm/s 上限换成 Q16 m/s；控制代码在 NED 下取负/正。 */
#define K3_STICK_VZ_UP_Q16 \
	((s32)(((s32)C_K3_HOLD_STICK_VZ_UP_MM_S * 65536 + 500) / 1000))
#define K3_STICK_VZ_DOWN_Q16 \
	((s32)(((s32)C_K3_HOLD_STICK_VZ_DOWN_MM_S * 65536 + 500) / 1000))

/* 离中杆量映射：死区边缘为 0，满杆为配置上限；返回 NED 目标垂速。
 * 杆量超出死区后才调用；中位死区由调用方判定。 */
static s32 k3_stick_target_vz_ned(s32 thr)
{
	s32 dead = C_K3_HOLD_STICK_CENTER_DEADBAND;
	s32 span = MOTOR_STICK_MAX - dead;
	s32 target;

	if (span <= 0) span = 1;
	if (thr > dead) {
		target = -((thr - dead) * K3_STICK_VZ_UP_Q16) / span;
		if (target < -K3_STICK_VZ_UP_Q16) target = -K3_STICK_VZ_UP_Q16;
	} else if (thr < -dead) {
		target = ((-thr - dead) * K3_STICK_VZ_DOWN_Q16) / span;
		if (target > K3_STICK_VZ_DOWN_Q16) target = K3_STICK_VZ_DOWN_Q16;
	} else {
		target = 0;
	}
	return target;
}

/* 切入初始化：总油门=手动油门，首拍 trim=0；按当拍 P 项反推积分，
 * 使首个控制拍的 P+I=0，避免把切入 P 修正重复叠加到总油门上。 */
static void k3_entry_track(K3Hold *a, s32 h_q16, s32 vz_q16, s32 manual)
{
	s32 dead = C_K3_HOLD_STICK_CENTER_DEADBAND;
	s32 vz_ned = -k3_clamp_s32(vz_q16, 5 * 65536);
	s32 target;
	s32 p_term;
	u8 center = (manual >= -dead && manual <= dead) ? 1u : 0u;

	s_center_mode = 0;  // 首个控制拍再按中位沿锁高
	s_z_ref_ned = -k3_clamp_s32(h_q16, K3_HEIGHT_SAFE_Q16);
	a->target_h_q16 = h_q16;
	a->base_throttle = manual;
	a->trim = 0;
	s_base_pwm = MotorMixer_Thrust(manual);
	s_limit_flags = center ? 0u : 0x40u;
	s_vz_target_rem = 0;
	s_pwm_rem = 0;
	s_trim_rem = 0;
	s_trim_q8 = 0;
	s_trim_out_rem = 0;

	target = center ? 0 : k3_stick_target_vz_ned(manual);
	s_target_vz_ned_q16 = target;
	p_term = k3_clamp_s32((target - vz_ned) * C_K3_HOLD_VZ_P,
						  C_K3_HOLD_ACC_LIMIT_Q16);
	s_vz_i_q16 = -p_term;
	s_vz_i_rem = 0;
}
#endif

/* 清空串级候选的定点余数和积分状态；切入时随后再写入基础 PWM。 */
static void k3_cascade_reset(void)
{
	s_z_ref_ned = 0;
	s_target_vz_ned_q16 = 0;
	s_base_pwm = 0;
	s_limit_flags = 0;
	s_vz_target_rem = 0;
	s_pwm_rem = 0;
	s_trim_rem = 0;
	s_trim_q8 = 0;
	s_trim_out_rem = 0;
	s_vz_i_q16 = 0;
	s_vz_i_rem = 0;
#if C_BARO64_K3_CASCADE_HOVER166
	s_center_mode = 0;
#endif
}

#endif

/* Q16 米对称舍入成整毫米；先拆整数和小数，避免 q16 * 1000 溢出。 */
static s32 k3_q16_to_mm(s32 q16)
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

static char *k3_put_str(char *p, const char *s)
{
	while (*s) *p++ = *s++;
	return p;
}

static char *k3_put_u32(char *p, u32 v)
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

static char *k3_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return k3_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return k3_put_u32(p, (u32)v);
}

static char *k3_put_hex32(char *p, u32 v)
{
	static const char hex[] = "0123456789ABCDEF";
	s8 i;

	for (i = 7; i >= 0; i--) *p++ = hex[(v >> (i * 4)) & 0x0Fu];
	return p;
}

/* K6 诊断帧：可核对模式、锁存高度、修正量、请求油门和四路实际 PWM。 */
static u8 k3_send(K3Hold *a, u32 now)
{
	char *p = k3_put_str(s_frame, "K6,");

	p = k3_put_hex32(p, now);
	*p++ = ',';
	p = k3_put_u32(p, a->emit_seq);
	*p++ = ',';
	p = k3_put_u32(p, a->mode);
	*p++ = ',';
	p = k3_put_u32(p, a->exit_reason);
	*p++ = ',';
	p = k3_put_u32(p, a->reject_reason);
	*p++ = ',';
	p = k3_put_u32(p, a->flags);
	*p++ = ',';
	p = k3_put_s32(p, k3_q16_to_mm(a->target_h_q16));
	*p++ = ',';
#if C_BARO64_K3_CASCADE_ANY
	// 串级候选增加目标垂速。内部为 NED，输出前转成向上为正，与 B6 一致。
	p = k3_put_s32(p, k3_q16_to_mm(-s_target_vz_ned_q16));
	*p++ = ',';
#endif
	p = k3_put_s32(p, k3_q16_to_mm(a->last_h_q16));
	*p++ = ',';
	p = k3_put_s32(p, k3_q16_to_mm(a->last_vz_q16));
	*p++ = ',';
	p = k3_put_s32(p, a->trim);
	*p++ = ',';
	p = k3_put_s32(p, a->base_throttle);
	*p++ = ',';
#if C_BARO64_K3_CASCADE_ANY
	// 基础 PWM 用切入基础油门换算；总请求油门见 req_thr。
	p = k3_put_s32(p, MotorMixer_Thrust(a->base_throttle));
	*p++ = ',';
#endif
	p = k3_put_s32(p, a->req_throttle);
	*p++ = ',';
#if C_BARO64_K3_CASCADE_ANY
	p = k3_put_u32(p, s_limit_flags);
	*p++ = ',';
#endif
#if C_BARO64_K3_CASCADE_HOVER166
	// 新版 K3 无固定悬停 PWM 和切入过渡：hover_pwm 记录切入基础 PWM，
	// offset 固定 0，保留列数兼容旧采集。定高/杆量控垂速由
	// limit_flags bit6 区分；target_vz、vz 和四路 PWM 见前面的列。
	p = k3_put_s32(p, MotorMixer_Thrust(a->base_throttle));
	*p++ = ',';
	p = k3_put_s32(p, 0);
	*p++ = ',';
#endif
	for (u8 i = 0; i < 4; i++) {
		*p++ = ',';
		p = k3_put_u32(p, a->pwm[i]);
	}
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

void K3Hold_Init(K3Hold *a)
{
	a->mode = K3_HOLD_OFF;
	a->exit_reason = K3_HOLD_EXIT_NONE;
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
	a->reserved = 0;
	for (u8 i = 0; i < 4; i++) a->pwm[i] = 0;
#if C_BARO64_K3_CASCADE_ANY
	k3_cascade_reset();
#endif
}

s32 K3Hold_Update(K3Hold *a, u8 key_press, u8 armed, u8 rc_valid,
				  u8 att_ready, u8 baro_ok, s32 h_q16, s32 vz_q16,
				  s32 manual_throttle)
{
	a->last_h_q16 = h_q16;
	a->last_vz_q16 = vz_q16;
	a->flags = (armed ? K3_FLAG_ARMED : 0u)
		| (rc_valid ? K3_FLAG_RC : 0u)
		| (att_ready ? K3_FLAG_ATT : 0u)
		| (baro_ok ? K3_FLAG_BARO : 0u);

	if (key_press) {
		a->key_count++;
		if (a->mode == K3_HOLD_ACTIVE) {
			// 第二次按键：立即停止修正，从当前输出平滑交回手动。
			a->return_out = k3_clamp_thr(a->base_throttle + a->trim);
			a->mode = K3_HOLD_RETURN;
			a->exit_reason = K3_HOLD_EXIT_SECOND_KEY;
			a->exit_count++;
			a->trim = 0;
#if C_BARO64_K3_CASCADE_ANY
			k3_cascade_reset();
#endif
			a->req_throttle = a->return_out;
			return a->return_out;
		}
		if (a->mode == K3_HOLD_RETURN) {
			// 交回过程中重复按键不再触发。
			a->req_throttle = a->return_out;
			return a->return_out;
		}
		if (!armed) {
			a->reject_reason = K3_HOLD_REJECT_NOT_ARMED;
		} else if (!rc_valid) {
			a->reject_reason = K3_HOLD_REJECT_RC;
		} else if (!att_ready) {
			a->reject_reason = K3_HOLD_REJECT_ATT;
		} else if (!baro_ok) {
			a->reject_reason = K3_HOLD_REJECT_BARO;
		} else {
			// 同一控制拍锁存当前滤波高度和当前基础油门；首拍 trim=0。
			a->mode = K3_HOLD_ACTIVE;
			a->exit_reason = K3_HOLD_EXIT_NONE;
			a->reject_reason = 0;
			a->target_h_q16 = h_q16;
			a->base_throttle = manual_throttle;
			a->trim = 0;
#if C_BARO64_K3_CASCADE_ANY
			// 两个串级候选都按 NED 锁存目标高度，并清空积分/余数。
			k3_cascade_reset();
#if C_BARO64_K3_CASCADE_HOVER166
			// 新版 K3：总油门从切入手动油门开始，按当拍 P 项反推积分，
			// 首个控制拍 P+I=0，避免把切入 P 修正重复叠加。
			k3_entry_track(a, h_q16, vz_q16, manual_throttle);
#else
			s_z_ref_ned = -k3_clamp_s32(h_q16, K3_HEIGHT_SAFE_Q16);
			// 锁存油门候选：修正换算基准为切入时手动油门对应的 PWM。
			s_base_pwm = MotorMixer_Thrust(manual_throttle);
#endif
#endif
			a->enter_count++;
			a->req_throttle = k3_clamp_thr(manual_throttle);
			return a->req_throttle;
		}
		a->reject_count++;
		a->req_throttle = k3_clamp_thr(manual_throttle);
		return a->req_throttle;
	}

	if (a->mode == K3_HOLD_RETURN) {
		if (!armed) {
			k3_exit_mode(a, K3_HOLD_EXIT_DISARMED);
			a->req_throttle = k3_clamp_thr(manual_throttle);
			return a->req_throttle;
		}
		// 只处理油门连续性：每拍最多走 RETURN_STEP 个推力单位。
		if (manual_throttle > a->return_out + C_K3_HOLD_RETURN_STEP) {
			a->return_out += C_K3_HOLD_RETURN_STEP;
		} else if (manual_throttle < a->return_out - C_K3_HOLD_RETURN_STEP) {
			a->return_out -= C_K3_HOLD_RETURN_STEP;
		} else {
			a->return_out = manual_throttle;
			a->mode = K3_HOLD_OFF;
		}
		a->req_throttle = k3_clamp_thr(a->return_out);
		return a->req_throttle;
	}

	if (a->mode != K3_HOLD_ACTIVE) {
		a->req_throttle = k3_clamp_thr(manual_throttle);
		return a->req_throttle;
	}
	if (!armed) {
		k3_exit_mode(a, K3_HOLD_EXIT_DISARMED);
		a->req_throttle = k3_clamp_thr(manual_throttle);
		return a->req_throttle;
	}
	if (!baro_ok) {
		// 气压失效立即停止修正，并平滑交回手动；急停/失联仍由安全层先停机。
		a->return_out = k3_clamp_thr(a->base_throttle + a->trim);
		a->mode = K3_HOLD_RETURN;
		a->exit_reason = K3_HOLD_EXIT_BARO_INVALID;
		a->exit_count++;
		a->trim = 0;
#if C_BARO64_K3_CASCADE_ANY
		k3_cascade_reset();
#endif
		a->req_throttle = a->return_out;
		return a->return_out;
	}

#if C_BARO64_K3_CASCADE_ANY
	{
		s32 z_ned;
		s32 vz_ned;
		s32 e_z;
		s32 vz_err_ned;
		s32 integral_q16;
		s32 a_cmd_ned;
		s32 pwm_num;
		s32 pwm_corr_q8;
		s32 pwm_q8_limit;
		s32 trim_num;
		s32 trim_target_q8;
		s32 trim_limit_q8;
		s32 trim_limit;
		s32 trim_step_q8;
		s32 out;
		u8 rate_limited = 0;

		s_target_vz_ned_q16 = 0;
		s_limit_flags = 0;
#if C_BARO64_K3_CASCADE_HOVER166
#if C_K3_HOLD_HOVER_LEGACY_LIMIT
		// 离线回放旧版：悬停路径仍按 ±40 杆量限幅。
		trim_limit = C_K3_HOLD_TRIM_LIMIT;
#else
		// 悬停候选去掉高度环 ±40 杆量限幅，修正上限放宽到内部
		// 输出限幅；实际可用行程仍由 MotorMixer 和 FlightSafety
		// 约束。锁存油门版继续使用 ±40。
		trim_limit = C_K3_HOLD_OUT_LIMIT;
#endif
#else
		trim_limit = C_K3_HOLD_TRIM_LIMIT;
#endif

		// Baro64Est 向上为正；控制器入口统一转换成 NED（向下为正）。
		z_ned = -k3_clamp_s32(h_q16, K3_HEIGHT_SAFE_Q16);
		vz_ned = -k3_clamp_s32(vz_q16, 5 * 65536);
#if C_BARO64_K3_CASCADE_HOVER166
		{
			// 中位定高/离中控垂速：只在进入中位的切换沿锁存一次高度，
			// 离中时高度误差不参与目标垂速。积分状态不在这里重置。
			s32 dead = C_K3_HOLD_STICK_CENTER_DEADBAND;
			u8 center = (manual_throttle >= -dead
						 && manual_throttle <= dead) ? 1u : 0u;

			if (center && !s_center_mode) {
				s_z_ref_ned = -k3_clamp_s32(h_q16, K3_HEIGHT_SAFE_Q16);
				a->target_h_q16 = h_q16;
				s_center_mode = 1;
				s_vz_target_rem = 0;
			} else if (!center && s_center_mode) {
				s_center_mode = 0;
				s_vz_target_rem = 0;
			}
		}
#endif
		e_z = s_z_ref_ned - z_ned;

#if C_BARO64_K3_CASCADE_HOVER166
		if (!s_center_mode) {
			// 离中：绕过高度外环，杆量直接映射到目标垂速；
			// 死区边缘为 0，满杆为配置的升/降上限。
			s_target_vz_ned_q16 = k3_stick_target_vz_ned(manual_throttle);
			s_limit_flags |= 0x40u;
		} else {
			// 当前新版 K3 中位定高：目标垂速 = 高度 P × 高度误差，
			// 直接送入垂速 PI，不再做 ±0.10/0.05 m/s 的前后限幅。
			// e_z 最大约 ±20 m（高度安全限幅 ±10 m 两侧），直接
			// e_z*H_P 会超过 s32；拆成整米和 Q16 小数两部分：
			// 默认 H_P=9830 时 frac*H_P < 6.5e8、whole*H_P < 2e5，
			// 均在 s32 内。
			s32 whole = e_z / 65536;
			s32 frac = e_z % 65536;
			s32 frac_prod = frac * C_K3_HOLD_H_P_Q16 + s_vz_target_rem;

			s_target_vz_ned_q16 = whole * C_K3_HOLD_H_P_Q16
								  + frac_prod / 65536;
			s_vz_target_rem = frac_prod % 65536;
		}
#else
		{
			// 历史锁存油门 P–PI：保留原有高度误差裁剪、
			// 100/50 mm/s 目标垂速限幅和 bit0/bit1 标志。
			s32 max_up_err;
			s32 max_dn_err;

			// 速度上限对应的高度误差，向上取整用于饱和判断。
			// 上升在 NED 为负，下降为正。
			max_up_err = (K3_VZ_UP_Q16 * 65536 + C_K3_HOLD_H_P_Q16 - 1)
						 / C_K3_HOLD_H_P_Q16;
			max_dn_err = (K3_VZ_DOWN_Q16 * 65536 + C_K3_HOLD_H_P_Q16 - 1)
						 / C_K3_HOLD_H_P_Q16;
			if (e_z <= -max_up_err) {
				// 低于目标：NED 目标垂速为负，最多上升 100 mm/s。
				s_target_vz_ned_q16 = -K3_VZ_UP_Q16;
				s_vz_target_rem = 0;
				s_limit_flags |= 0x01u;
			} else if (e_z >= max_dn_err) {
				// 高于目标：NED 目标垂速为正，最多下降 50 mm/s。
				s_target_vz_ned_q16 = K3_VZ_DOWN_Q16;
				s_vz_target_rem = 0;
				s_limit_flags |= 0x02u;
			} else {
				// 线性区带余数换算，避免很小的持续误差被连续取整吞掉。
				s32 prod = e_z * C_K3_HOLD_H_P_Q16 + s_vz_target_rem;
				s_target_vz_ned_q16 = prod / 65536;
				s_vz_target_rem = prod % 65536;
			}
			// 余数可能把线性区结果推过边界，再做一次最终限幅。
			if (s_target_vz_ned_q16 < -K3_VZ_UP_Q16) {
				s_target_vz_ned_q16 = -K3_VZ_UP_Q16;
				s_vz_target_rem = 0;
				s_limit_flags |= 0x01u;
			} else if (s_target_vz_ned_q16 > K3_VZ_DOWN_Q16) {
				s_target_vz_ned_q16 = K3_VZ_DOWN_Q16;
				s_vz_target_rem = 0;
				s_limit_flags |= 0x02u;
			}
		}
#endif

		// 修正线性化基准取当前实际总油门（切入基础 + 上一拍 PI 修正），
		// 不再使用固定悬停 PWM。
		s_base_pwm = MotorMixer_Thrust(a->base_throttle + a->trim);

		// 垂速内环：vz_ref_ned − vz_ned，NED 下正为向下。
		vz_err_ned = s_target_vz_ned_q16 - vz_ned;

		integral_q16 = s_vz_i_q16;
#if C_K3_HOLD_VZ_I_NUM != 0
		{
			s32 pending = s_vz_i_rem
						  + vz_err_ned * C_K3_HOLD_VZ_I_NUM;
			s32 next_i = s_vz_i_q16 + pending / C_K3_HOLD_VZ_I_DIV;
			s32 cur_out = a->base_throttle + a->trim;
			s32 cur_pwm = MotorMixer_Thrust(cur_out);
			// 基础油门 ±307 对应的实际 PWM 边界：下限 60、上限 330。
			s32 pwm_min = MotorMixer_Thrust(-MOTOR_STICK_MAX);
			s32 pwm_max = MotorMixer_Thrust(MOTOR_STICK_MAX);
			u8 add_thrust = (vz_err_ned < 0) ? 1u : 0u;
			u8 reduce_thrust = (vz_err_ned > 0) ? 1u : 0u;
			u8 frozen = 0;

#if C_BARO64_K3_CASCADE_HOVER166
			next_i = k3_clamp_s32(next_i, C_K3_HOLD_HOVER_I_LIMIT_Q16);
#else
			next_i = k3_clamp_s32(next_i, C_K3_HOLD_VZ_I_LIMIT_Q16);
#endif
			// 抗饱和按实际可实现的 PWM 行程判断。cur_out 是当前总油门
			// （切入基础 + PI 修正）；到上限还要求加推力，或到下限
			// 还要求减推力时冻结积分及余数，误差反向时允许退回。
#if C_BARO64_K3_CASCADE_HOVER166 && !C_K3_HOLD_HOVER_LEGACY_LIMIT
			// 生产悬停候选不再用 ±40 杆量本身冻结，只看实际 PWM 边界。
			if (add_thrust && cur_pwm >= pwm_max) {
				frozen = 1;
			} else if (reduce_thrust && cur_pwm <= pwm_min) {
				frozen = 1;
			}
#else
			// 锁存油门版和旧限幅回放继续把 ±40 杆量作为抗饱和条件。
			if (add_thrust && (a->trim >= trim_limit
							   || cur_pwm >= pwm_max)) {
				frozen = 1;
			} else if (reduce_thrust
					   && (a->trim <= -trim_limit
						   || cur_pwm <= pwm_min)) {
				frozen = 1;
			}
#endif
			if (!frozen) {
				s_vz_i_q16 = next_i;
				s_vz_i_rem = pending % C_K3_HOLD_VZ_I_DIV;
				integral_q16 = next_i;
			} else {
				// 冻结时控制输出继续使用冻结后的积分状态。
				integral_q16 = s_vz_i_q16;
				s_limit_flags |= 0x20u;
			}
		}
#endif
		// NED 加速度：正=向下加速，负=向上加速。
		a_cmd_ned = vz_err_ned * C_K3_HOLD_VZ_P + integral_q16;
		a_cmd_ned = k3_clamp_s32(a_cmd_ned, C_K3_HOLD_ACC_LIMIT_Q16);

		// 推力近似 ∝ PWM²；NED 正加速度要求减推力，所以取负号。
		// 实际下降比目标快时 vz_err_ned 为负，a_cmd_ned 为负，PWM 修正
		// 为正，增加推力刹车。PWM 修正用 Q8 保存并跨拍累加余数。
		pwm_num = -(s_base_pwm * a_cmd_ned) + s_pwm_rem;
		pwm_corr_q8 = pwm_num / K3_PWM_SCALE_Q8;
		s_pwm_rem = pwm_num % K3_PWM_SCALE_Q8;

		// 先限制到当前修正上限对应的 PWM 范围，避免后续乘杆量时
		// 溢出。悬停候选的上限是输出限幅，锁存油门版仍是 ±40。
		// 上限 1000 杆量时 pwm_q8_limit 约 117000；2g、330 PWM
		// 对应的 pwm_corr_q8 约 84500，后续 trim_num < 36M，
		// 中间值仍在 s32 范围内。
		trim_limit_q8 = trim_limit * K3_TRIM_Q8_PER_UNIT;
		pwm_q8_limit = (trim_limit_q8 * MOTOR_THR_SPAN
						+ MOTOR_STICK_MAX - 1) / MOTOR_STICK_MAX
					   + K3_TRIM_Q8_PER_UNIT;
		if (pwm_corr_q8 > pwm_q8_limit) {
			pwm_corr_q8 = pwm_q8_limit;
			s_pwm_rem = 0;
		} else if (pwm_corr_q8 < -pwm_q8_limit) {
			pwm_corr_q8 = -pwm_q8_limit;
			s_pwm_rem = 0;
		}

		// PWM 修正按本地斜率换回 Q8 推力杆量，同样保留余数。
		trim_num = pwm_corr_q8 * MOTOR_STICK_MAX + s_trim_rem;
		trim_target_q8 = trim_num / MOTOR_THR_SPAN;
		s_trim_rem = trim_num % MOTOR_THR_SPAN;
		if (trim_target_q8 > trim_limit_q8) {
			trim_target_q8 = trim_limit_q8;
			s_trim_rem = 0;
		} else if (trim_target_q8 < -trim_limit_q8) {
			trim_target_q8 = -trim_limit_q8;
			s_trim_rem = 0;
		}

		// 保留修正变化率限制：每拍朝目标修正最多走 TRIM_STEP 个杆量单位。
		trim_step_q8 = C_K3_HOLD_TRIM_STEP * K3_TRIM_Q8_PER_UNIT;
		if (trim_target_q8 > s_trim_q8 + trim_step_q8) {
			s_trim_q8 += trim_step_q8;
			rate_limited = 1;
		} else if (trim_target_q8 < s_trim_q8 - trim_step_q8) {
			s_trim_q8 -= trim_step_q8;
			rate_limited = 1;
		} else {
			s_trim_q8 = trim_target_q8;
		}
		// 输出和诊断用整数杆量；把 Q8 余数带到下一拍，保留小于
		// 1 个杆量单位的持续修正，避免被整数取整吞掉。
		{
			s32 trim_sum = s_trim_q8 + s_trim_out_rem;
			a->trim = trim_sum / K3_TRIM_Q8_PER_UNIT;
			s_trim_out_rem = trim_sum % K3_TRIM_Q8_PER_UNIT;
		}
		// 整数输出同样按当前修正上限限幅；悬停候选可超过 40。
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
		if (out > C_K3_HOLD_OUT_LIMIT) {
			out = C_K3_HOLD_OUT_LIMIT;
			s_limit_flags |= 0x10u;
		} else if (out < -C_K3_HOLD_OUT_LIMIT) {
			out = -C_K3_HOLD_OUT_LIMIT;
			s_limit_flags |= 0x10u;
		}
		a->req_throttle = out;
		return out;
	}
#else
	{
		s32 error_q16;
		s32 raw_trim;

		// 向上为正：h 低于目标时误差为负，修正为正（加推力）；
		// h 高于目标时误差为正，修正为负（减推力）。
		error_q16 = h_q16 - a->target_h_q16;
		// 垂速阻尼沿用同一符号约定；初值 0 时该项关闭，垂速只用于记录。
		error_q16 += (vz_q16 * (s32)C_K3_HOLD_VZ_DAMP_MS) / 1000;
		raw_trim = -error_q16 / (s32)C_K3_HOLD_P_DIV;
		if (raw_trim > C_K3_HOLD_TRIM_LIMIT) raw_trim = C_K3_HOLD_TRIM_LIMIT;
		if (raw_trim < -C_K3_HOLD_TRIM_LIMIT) raw_trim = -C_K3_HOLD_TRIM_LIMIT;

		// 保留修正变化率限制：每拍朝目标修正最多走 TRIM_STEP。
		if (raw_trim > a->trim + C_K3_HOLD_TRIM_STEP) {
			a->trim += C_K3_HOLD_TRIM_STEP;
		} else if (raw_trim < a->trim - C_K3_HOLD_TRIM_STEP) {
			a->trim -= C_K3_HOLD_TRIM_STEP;
		} else {
			a->trim = raw_trim;
		}
		a->req_throttle = k3_clamp_thr(a->base_throttle + a->trim);
		return a->req_throttle;
	}
#endif
}

void K3Hold_Service(K3Hold *a, u32 now, const u16 pwm[4])
{
	u8 i;

	for (i = 0; i < 4; i++) a->pwm[i] = pwm[i];

	// 到发送周期后保留一条待发帧；串口忙时下一拍继续尝试。
	if (!a->pending && (u32)(now - a->emit_tick) >= K3_TELEM_TICKS) {
		a->emit_tick = now;
		a->emit_seq++;
		a->pending = 1;
	}
	if (a->pending && uart_send_end) {
		if (k3_send(a, now)) a->pending = 0;
	}
}

s32 K3Hold_GetTargetVzUpQ16(const K3Hold *a)
{
#if C_BARO64_K3_CASCADE_ANY
	(void)a;
	// 内部 NED 向下为正，诊断和界面统一转成向上为正。
	return -s_target_vz_ned_q16;
#else
	(void)a;
	return 0;
#endif
}

u8 K3Hold_GetLimitFlags(const K3Hold *a)
{
#if C_BARO64_K3_CASCADE_ANY
	(void)a;
	return s_limit_flags;
#else
	(void)a;
	return 0;
#endif
}

s32 K3Hold_GetVzIntegralQ16(const K3Hold *a)
{
#if C_BARO64_K3_CASCADE_ANY
	(void)a;
	// 内部 NED 加速度积分，测试用它核对积分方向和抗饱和冻结。
	return s_vz_i_q16;
#else
	(void)a;
	return 0;
#endif
}
#endif /* C_BARO64_K3_ANY */
