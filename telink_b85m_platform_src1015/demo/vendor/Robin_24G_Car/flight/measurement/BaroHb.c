#include "FlightConfig.h"
#include "BaroHb.h"
#include "BaroPwmLinearComp.h"

#define BHB_ZERO_TICKS \
	((u32)C_BARO_ZERO_MS * FLIGHT_TICKS_PER_MS)
#define BHB_MAX_AGE_TICKS \
	((u32)C_BARO_MAX_AGE_MS * FLIGHT_TICKS_PER_MS)

/* 0.1 Pa 对应 8.5 mm，即 Q16 下 557.056；拆成整数和小数两部分，
 * 避免大压力差时中间乘积溢出 32 位。 */
#define BHB_Q16_PER_0P1PA_WHOLE   557
#define BHB_Q16_PER_0P1PA_FRAC    56

static u32 s_zero_start;
static u32 s_zero_n;
static s32 s_zero_sum;
static s32 s_zero_pa;
static u8 s_zero_ready;

static s32 s_hb_q16;
static s32 s_last_pa;
static u32 s_last_tick;
static u32 s_last_seq;
static u32 s_dt_ms;
static u8 s_have_sample;
static u8 s_valid;
static u8 s_expired;
static u8 s_recovered;

/* 0.1 Pa 计数差直接换 Q16 米；不在中间取整到 mm。 */
static s32 pressure_to_hb_q16(s32 pressure_01pa)
{
	s32 delta = s_zero_pa - pressure_01pa;
	s32 whole = delta * BHB_Q16_PER_0P1PA_WHOLE;
	s32 frac = (delta * BHB_Q16_PER_0P1PA_FRAC) / 1000;

	return whole + frac;
}

/* 只在 B6 打包时把 Q16 米对称舍入为整 mm。
 * 先拆整数和小数部分，避免 q16 * 1000 在约 ±32.8 m 处溢出 32 位。 */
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

void BaroHb_Init(void)
{
	s_zero_start = 0;
	s_zero_n = 0;
	s_zero_sum = 0;
	s_zero_pa = 0;
	s_zero_ready = 0;
	s_hb_q16 = 0;
	s_last_pa = 0;
	s_last_tick = 0;
	s_last_seq = 0;
	s_dt_ms = 0;
	s_have_sample = 0;
	s_valid = 0;
	s_expired = 0;
	s_recovered = 0;
}

void BaroHb_OnSample(u32 now, const BaroMeasureSample *sample,
					 const u16 pwm[4])
{
	u32 dt_ticks;
	s32 hb_q16;
	s32 comp_pa;

	(void)now;
	if (!sample) return;
	if (s_have_sample
		&& (sample->sequence == s_last_seq
			|| sample->tick == s_last_tick)) {
		return;
	}
	s_last_seq = sample->sequence;
	// s_last_pa 保留芯片温补原始压力，供 B6/PM 遥测；HB 用补偿后压力。
	s_last_pa = sample->pressure_01pa;
#if C_BARO_PWM_LINEAR_COMP
	comp_pa = BaroPwmLinearComp_Apply(sample->pressure_01pa, pwm);
#else
	(void)pwm;
	comp_pa = sample->pressure_01pa;
#endif

	if (!s_zero_ready) {
		if (!s_zero_n) s_zero_start = sample->tick;
		s_zero_sum += comp_pa;
		s_zero_n++;
		if ((u32)(sample->tick - s_zero_start) >= BHB_ZERO_TICKS
			&& s_zero_n >= C_BARO_MIN_ZERO_SAMPLES) {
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

	hb_q16 = pressure_to_hb_q16(comp_pa);

	if (!s_valid || s_expired || !s_have_sample
		|| (u32)(sample->tick - s_last_tick) > BHB_MAX_AGE_TICKS) {
		// 零点后首样本、过期恢复首样本都直接对齐，不做差分。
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
	s_dt_ms = (dt_ticks + FLIGHT_TICKS_PER_MS / 2u) / FLIGHT_TICKS_PER_MS;
	if (!s_dt_ms) s_dt_ms = 1;

	s_hb_q16 = hb_q16;
	s_recovered = 0;
	s_last_tick = sample->tick;
	s_have_sample = 1;
	s_valid = 1;
	s_expired = 0;
}

void BaroHb_Service(u32 now)
{
	if (s_valid && (u32)(now - s_last_tick) > BHB_MAX_AGE_TICKS) {
		s_valid = 0;
		s_expired = 1;
	}
}

void BaroHb_GetQ16(s32 *hb_q16)
{
	if (hb_q16) *hb_q16 = s_hb_q16;
}

u8 BaroHb_GetFlags(void)
{
	u8 flags = 0;

	if (s_zero_ready) flags |= BARO_HB_FLAG_ZERO;
	if (s_valid) flags |= BARO_HB_FLAG_VALID;
	if (s_expired) flags |= BARO_HB_FLAG_EXPIRED;
	if (s_recovered) flags |= BARO_HB_FLAG_RECOVER;
	return flags;
}

u8 BaroHb_HasSample(void)
{
	return s_have_sample;
}

s32 BaroHb_GetPressure01Pa(void)
{
	return s_last_pa;
}

u32 BaroHb_GetSampleTick(void)
{
	return s_last_tick;
}

u32 BaroHb_GetDtMs(void)
{
	return s_dt_ms;
}

s32 BaroHb_Q16ToMM(s32 q16)
{
	return q16_m_to_mm(q16);
}
