#include "FlightConfig.h"

#if C_BARO64_EST_DIAG || C_BARO64_K3_ANY
#include "Baro64Est.h"
#include "UserUart.h"
#ifdef FLIGHT_HOST_TEST
extern unsigned int clock_time(void);
#else
#include "driver.h"
#endif

#define B64_ZERO_TICKS \
	((u32)C_BARO64_ZERO_MS * FLIGHT_TICKS_PER_MS)
#define B64_MAX_AGE_TICKS \
	((u32)C_BARO_MAX_AGE_MS * FLIGHT_TICKS_PER_MS)
#define B64_TELEM_TICKS \
	((u32)C_BARO64_TELEM_MS * FLIGHT_TICKS_PER_MS)

/* 截止频率 → 整数毫秒：τ=1000/(2πf_c)，+0.5 四舍五入。
 * 该表达式只用于静态常量初始化，TC32 在编译期折叠成整数；逐样本路径
 * 只读整数 tau/alpha，不产生软浮点。 */
#define B64_TAU_MS(fc_hz) \
	((s32)(1000.0f / (6.283185307179586f * (fc_hz)) + 0.5f))

#if C_BARO64_K3_ANY || C_BARO64_MOTOR_DIAG
/* K3/电机诊断高度用 Hz 参数；纯诊断高度仍用固定 500 ms。 */
static const s32 s_height_tau_ms =
	B64_TAU_MS(C_BARO64_K3_HEIGHT_FC_HZ);
#else
static const s32 s_height_tau_ms = C_BARO64_HEIGHT_TAU_MS;
#endif
/* 垂速两版共用同一截止频率参数。 */
static const s32 s_vz_tau_ms = B64_TAU_MS(C_BARO64_VZ_FC_HZ);

/* Q16 定点：高度 1 LSB = 1/65536 m ≈ 0.0153 mm；垂速 1 LSB ≈ 0.0153 mm/s。
 * 0.1 Pa 对应 8.5 mm，即 Q16 下 557.056；拆成整数和小数两部分，避免
 * 大压力差时中间乘积溢出 32 位。 */
#define B64_Q16_PER_0P1PA_WHOLE   557
#define B64_Q16_PER_0P1PA_FRAC    56

#define B64_FLAG_ZERO      0x01u
#define B64_FLAG_VALID     0x02u
#define B64_FLAG_EXPIRED   0x04u
#define B64_FLAG_RECOVER   0x08u

static u32 s_zero_start;
static u32 s_zero_n;
static s32 s_zero_sum;
static s32 s_zero_pa;
static u8  s_zero_ready;

// 估计器内部全部为 Q16 SI：m、m/s。
static s32 s_hb_q16;
static s32 s_h_q16;
static s32 s_prev_h_q16;
static s32 s_vz_q16;
static s32 s_h_rem;
static s32 s_vz_rem;

static s32 s_last_pa;
static u32 s_last_tick;
static u32 s_last_seq;
static u32 s_dt_ms;
static u8  s_have_sample;
static u8  s_valid;
static u8  s_expired;
static u8  s_recovered;

static u32 s_emit_tick;
static u32 s_emit_seq;
static u8  s_pending;
static u16 s_pwm[4];
static char s_frame[88];

static char *b64_put_str(char *p, const char *s)
{
	while (*s) *p++ = *s++;
	return p;
}

static char *b64_put_u32(char *p, u32 v)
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

static char *b64_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return b64_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return b64_put_u32(p, (u32)v);
}

static char *b64_put_hex32(char *p, u32 v)
{
	static const char hex[] = "0123456789ABCDEF";
	s8 i;

	for (i = 7; i >= 0; i--) *p++ = hex[(v >> (i * 4)) & 0x0Fu];
	return p;
}

// 0.1 Pa 计数差直接换 Q16 米；不在中间取整到 mm。
static s32 pressure_to_hb_q16(s32 pressure_01pa)
{
	s32 delta = s_zero_pa - pressure_01pa;
	s32 whole = delta * B64_Q16_PER_0P1PA_WHOLE;
	s32 frac = (delta * B64_Q16_PER_0P1PA_FRAC) / 1000;

	return whole + frac;
}

// 正负对称的 Q16 一阶增量；余数留在 *rem，避免小增量被长期舍掉。
// 用高/低 16 位拆分乘法，避免引入 64 位乘除辅助函数。
static s32 q16_step(s32 diff, s32 alpha_q16, s32 *rem)
{
	u32 mag;
	u32 hi;
	u32 lo;
	u32 prod;
	u32 rem_mag;
	u32 step;
	u8 neg = diff < 0;

	mag = neg ? (u32)(-diff) : (u32)diff;
	hi = mag >> 16;
	lo = mag & 0xFFFFu;
	// lo*alpha 最大 0xFFFF*0x10000 = 0xFFFF0000，仍在 u32 内。
	prod = hi * (u32)alpha_q16 + ((lo * (u32)alpha_q16) >> 16);
	rem_mag = (*rem < 0) ? (u32)(-*rem) : (u32)*rem;
	rem_mag += (lo * (u32)alpha_q16) & 0xFFFFu;
	prod += rem_mag >> 16;
	*rem = (s32)(rem_mag & 0xFFFFu);
	step = prod;
	if (neg) {
		*rem = -*rem;
		return -(s32)step;
	}
	return (s32)step;
}

// 只在 B6 打包时把 Q16 米/米每秒对称舍入为整 mm/mm/s。
// 先拆整数和小数部分，避免 q16 * 1000 在约 ±32.8 m 处溢出 32 位。
static s32 q16_m_to_mm(s32 q16)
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

// 把 Q16 高度差换算成 Q16 垂速：diff * 1000 / dt_ms。
// 按 dt 拆分整数和余数，避免 diff * 1000 溢出；结果对称舍入并饱和。
static s32 q16_diff_to_vz(s32 diff, u32 dt_ms)
{
	u32 mag;
	u32 q;
	u32 r;
	u32 res;
	u8 neg = diff < 0;

	if (!dt_ms) return 0;
	mag = neg ? (u32)(-(diff + 1)) + 1u : (u32)diff;
	q = mag / dt_ms;
	r = mag % dt_ms;
	// q * 1000 超过 s32 正端时直接饱和，正常高度差不会到这里。
	if (q > 2147483u) {
		return neg ? (-2147483647 - 1) : 2147483647;
	}
	res = q * 1000u + (r * 1000u + dt_ms / 2u) / dt_ms;
	if (res > 2147483647u) {
		return neg ? (-2147483647 - 1) : 2147483647;
	}
	return neg ? -(s32)res : (s32)res;
}

static u8 b64_send(void)
{
	char *p;
	u8 flags = 0;

	if (s_zero_ready) flags |= B64_FLAG_ZERO;
	if (s_valid) flags |= B64_FLAG_VALID;
	if (s_expired) flags |= B64_FLAG_EXPIRED;
	if (s_recovered) flags |= B64_FLAG_RECOVER;

	p = b64_put_str(s_frame, "B6,");
	p = b64_put_hex32(p, clock_time());
	*p++ = ',';
	p = b64_put_u32(p, s_emit_seq);
	*p++ = ',';
	for (u8 i = 0; i < 4; i++) {
		p = b64_put_u32(p, s_pwm[i]);
		*p++ = ',';
	}
	p = b64_put_s32(p, q16_m_to_mm(s_hb_q16));
	*p++ = ',';
	p = b64_put_s32(p, q16_m_to_mm(s_h_q16));
	*p++ = ',';
	p = b64_put_s32(p, q16_m_to_mm(s_vz_q16));
	*p++ = ',';
	p = b64_put_s32(p, s_last_pa);
	*p++ = ',';
	p = b64_put_hex32(p, s_last_tick);
	*p++ = ',';
	p = b64_put_u32(p, s_dt_ms);
	*p++ = ',';
	p = b64_put_u32(p, flags);
	*p++ = '\n';
	*p = 0;
	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

s32 Baro64Est_Q16ToMM(s32 q16)
{
	return q16_m_to_mm(q16);
}

u8 Baro64Est_GetFlags(void)
{
	u8 flags = 0;

	if (s_zero_ready) flags |= B64_FLAG_ZERO;
	if (s_valid) flags |= B64_FLAG_VALID;
	if (s_expired) flags |= B64_FLAG_EXPIRED;
	if (s_recovered) flags |= B64_FLAG_RECOVER;
	return flags;
}

void Baro64Est_GetQ16(s32 *hb_q16, s32 *h_q16, s32 *vz_q16)
{
	if (hb_q16) *hb_q16 = s_hb_q16;
	if (h_q16) *h_q16 = s_h_q16;
	if (vz_q16) *vz_q16 = s_vz_q16;
}

u8 Baro64Est_GetControl(u32 now, s32 *h_q16, s32 *vz_q16, u32 *sample_tick)
{
	if (h_q16) *h_q16 = s_h_q16;
	if (vz_q16) *vz_q16 = s_vz_q16;
	if (sample_tick) *sample_tick = s_last_tick;
	if (!s_zero_ready || !s_have_sample) return 0;
	// 用当前控制拍与最后一条压力样本 tick 的无符号差判断年龄，覆盖回绕。
	return ((u32)(now - s_last_tick) <= B64_MAX_AGE_TICKS) ? 1u : 0u;
}

void Baro64Est_Init(u32 now)
{
	s_zero_start = 0;
	s_zero_n = 0;
	s_zero_sum = 0;
	s_zero_pa = 0;
	s_zero_ready = 0;
	s_hb_q16 = 0;
	s_h_q16 = 0;
	s_prev_h_q16 = 0;
	s_vz_q16 = 0;
	s_h_rem = 0;
	s_vz_rem = 0;
	s_last_pa = 0;
	s_last_tick = 0;
	s_last_seq = 0;
	s_dt_ms = 0;
	s_have_sample = 0;
	s_valid = 0;
	s_expired = 0;
	s_recovered = 0;
	s_emit_tick = now;
	s_emit_seq = 0;
	s_pending = 0;
	for (u8 i = 0; i < 4; i++) s_pwm[i] = 0;
}

void Baro64Est_OnSample(u32 now, const BaroMeasureSample *sample)
{
	u32 dt_ticks;
	u32 dt_ms;
	s32 hb_q16;
	s32 alpha_h;
	s32 alpha_v;
	s32 vz_raw;
	s32 dh;

	if (!sample) return;
	if (s_have_sample
		&& (sample->sequence == s_last_seq
			|| sample->tick == s_last_tick)) {
		return;
	}
	s_last_seq = sample->sequence;
	s_last_pa = sample->pressure_01pa;

	if (!s_zero_ready) {
		if (!s_zero_n) s_zero_start = sample->tick;
		s_zero_sum += sample->pressure_01pa;
		s_zero_n++;
		if ((u32)(sample->tick - s_zero_start) >= B64_ZERO_TICKS
			&& s_zero_n >= C_BARO64_MIN_ZERO_SAMPLES) {
			s_zero_pa = (s_zero_sum + (s32)(s_zero_n / 2u))
				/ (s32)s_zero_n;
			s_zero_ready = 1;
			// 零点窗口建立后按“首样本”初始化，不置恢复位。
			s_have_sample = 0;
		} else {
			s_last_tick = sample->tick;
			s_have_sample = 1;
			return;
		}
	}

	hb_q16 = pressure_to_hb_q16(sample->pressure_01pa);

	if (!s_valid || s_expired || !s_have_sample
		|| (u32)(sample->tick - s_last_tick) > B64_MAX_AGE_TICKS) {
		// 零点后首样本、过期恢复首样本都直接对齐，不做差分。
		s_h_q16 = hb_q16;
		s_prev_h_q16 = hb_q16;
		s_vz_q16 = 0;
		s_h_rem = 0;
		s_vz_rem = 0;
		s_dt_ms = 0;
		s_valid = 1;
		s_expired = 0;
		s_recovered = s_have_sample ? 1u : 0u;
		s_have_sample = 1;
		s_last_tick = sample->tick;
		s_hb_q16 = hb_q16;
		return;
	}

	dt_ticks = sample->tick - s_last_tick;
	// 按实际 tick 取最近的整毫秒；64 Hz 的 15.625 ms 记为 16 ms。
	dt_ms = (dt_ticks + FLIGHT_TICKS_PER_MS / 2u) / FLIGHT_TICKS_PER_MS;
	if (!dt_ms) dt_ms = 1;

	// 高度一阶低通，alpha = dt / (tau + dt)，Q16；余数保留。
	alpha_h = (s32)((dt_ms * 65536u)
					/ (dt_ms + s_height_tau_ms));
	dh = hb_q16 - s_h_q16;
	s_h_q16 += q16_step(dh, alpha_h, &s_h_rem);

	// 对更新后的 Q16 高度差分，得到 Q16 m/s；再由 2.0 s 低通。
	// 用拆分除法避免高度差乘 1000 时溢出。
	vz_raw = q16_diff_to_vz(s_h_q16 - s_prev_h_q16, dt_ms);
	alpha_v = (s32)((dt_ms * 65536u)
					/ (dt_ms + s_vz_tau_ms));
	s_vz_q16 += q16_step(vz_raw - s_vz_q16, alpha_v, &s_vz_rem);
	s_prev_h_q16 = s_h_q16;

	s_hb_q16 = hb_q16;
	s_dt_ms = dt_ms;
	s_recovered = 0;
	s_last_tick = sample->tick;
	s_have_sample = 1;
	s_valid = 1;
	s_expired = 0;
	(void)now;
}

void Baro64Est_Service(u32 now, const u16 pwm[4])
{
	if (!s_have_sample) return;

	if (s_valid && (u32)(now - s_last_tick) > B64_MAX_AGE_TICKS) {
		s_valid = 0;
		s_expired = 1;
	}

	for (u8 i = 0; i < 4; i++) s_pwm[i] = pwm[i];

	if ((u32)(now - s_emit_tick) >= B64_TELEM_TICKS) {
		s_emit_tick = now;
		s_emit_seq++;
		s_pending = 1;
	}
	if (s_pending && uart_send_end) {
		if (b64_send()) s_pending = 0;
	}
}

#endif /* C_BARO64_EST_DIAG || C_BARO64_K3_ANY */
