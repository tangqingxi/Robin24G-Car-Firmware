#include "FlightConfig.h"

#if C_BARO_PWM_MEASURE
#include "BaroPwmMeasure.h"

u8 UartTrySend(unsigned char *dat, unsigned char len);
#ifndef FLIGHT_HOST_TEST
#include "driver.h"
unsigned char *UartIdleTxBuffer(void);
#endif

/*
 * PM 帧：
 *   PM,sample_tick_hex,seq,pressure_01pa,ctrl_tick_hex,
 *      pwm0,pwm1,pwm2,pwm3,hb_mm,h_mm,vz_mm_s,age_us,drop,flags,
 *      raw_temp,temp_tick_hex
 *
 * - sample_tick/seq/pressure 来自 BaroMeasure 的新有效样本；
 * - ctrl_tick 是消费该样本并锁存四路 PWM 的控制拍；
 * - PWM 是 FlightSafety_Apply 之后的四路实际输出；
 * - age_us = ctrl_tick - sample_tick，用于检查换档对齐误差；
 * - flags 低 4 位为 HB 状态，bit4 已解锁，bit5 温度 tick 有效；
 * - drop 为累计丢 PM 帧数；raw_temp 为 LPC2623 原始温度计数。
 */
typedef struct {
	u32 sample_tick;
	u32 seq;
	s32 pressure_01pa;
	u32 ctrl_tick;
	u16 pwm[4];
	s32 hb_mm;
	s32 h_mm;
	s32 vz_mm_s;
	s32 raw_temp;
	u32 temp_tick;
	u8 flags;
	u8 valid;
} BaroPwmPending;

static BaroPwmPending s_pending;
static u32 s_drop;
static u32 s_last_seq;
static u32 s_last_sample_tick;
static u8 s_have_last;
#ifdef FLIGHT_HOST_TEST
static char s_frame[160];
#endif

static char *pm_put_str(char *p, const char *s)
{
	while (*s) *p++ = *s++;
	return p;
}

static char *pm_put_u32(char *p, u32 v)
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

static char *pm_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return pm_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return pm_put_u32(p, (u32)v);
}

static char *pm_put_hex32(char *p, u32 v)
{
	static const char hex[] = "0123456789ABCDEF";
	s8 i;

	for (i = 7; i >= 0; i--) *p++ = hex[(v >> (i * 4)) & 0x0Fu];
	return p;
}

/* Q16 米对称舍入成整毫米，避免 q16 * 1000 溢出。 */
static s32 pm_q16_to_mm(s32 q16)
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

static u8 pm_send(void)
{
#ifdef FLIGHT_HOST_TEST
	char *frame = s_frame;
#else
	char *frame = (char *)UartIdleTxBuffer();
	if (!frame) return 0;
#endif
	u32 age_ticks = s_pending.ctrl_tick - s_pending.sample_tick;
	u32 age_us;
	char *p = pm_put_str(frame, "PM,");

	// tick 回绕时按刚采样处理，避免无符号差变成很大的年龄。
	if (age_ticks > 0x80000000u) age_ticks = 0;
	age_us = age_ticks / FLIGHT_TICKS_PER_US;

	p = pm_put_hex32(p, s_pending.sample_tick);
	*p++ = ',';
	p = pm_put_u32(p, s_pending.seq);
	*p++ = ',';
	p = pm_put_s32(p, s_pending.pressure_01pa);
	*p++ = ',';
	p = pm_put_hex32(p, s_pending.ctrl_tick);
	*p++ = ',';
	for (u8 i = 0; i < 4; i++) {
		p = pm_put_u32(p, s_pending.pwm[i]);
		*p++ = ',';
	}
	p = pm_put_s32(p, s_pending.hb_mm);
	*p++ = ',';
	p = pm_put_s32(p, s_pending.h_mm);
	*p++ = ',';
	p = pm_put_s32(p, s_pending.vz_mm_s);
	*p++ = ',';
	p = pm_put_u32(p, age_us);
	*p++ = ',';
	p = pm_put_u32(p, s_drop);
	*p++ = ',';
	p = pm_put_u32(p, s_pending.flags);
	*p++ = ',';
	p = pm_put_s32(p, s_pending.raw_temp);
	*p++ = ',';
	p = pm_put_hex32(p, s_pending.temp_tick);
	*p++ = '\n';
	return UartTrySend((unsigned char *)frame, (unsigned char)(p - frame));
}

void BaroPwmMeasure_Init(void)
{
	s_pending.sample_tick = 0;
	s_pending.seq = 0;
	s_pending.pressure_01pa = 0;
	s_pending.ctrl_tick = 0;
	for (u8 i = 0; i < 4; i++) s_pending.pwm[i] = 0;
	s_pending.hb_mm = 0;
	s_pending.h_mm = 0;
	s_pending.vz_mm_s = 0;
	s_pending.raw_temp = 0;
	s_pending.temp_tick = 0;
	s_pending.flags = 0;
	s_pending.valid = 0;
	s_drop = 0;
	s_last_seq = 0;
	s_last_sample_tick = 0;
	s_have_last = 0;
}

void BaroPwmMeasure_OnSample(u32 now, const BaroMeasureSample *sample,
							 const u16 pwm[4], s32 hb_q16, s32 h_q16,
							 s32 vz_q16, u8 hb_flags, u8 armed)
{
	if (!sample) return;

	// BaroMeasure_Service 推进状态时 GetSample 可能再次返回上一个有效样本。
	// 在锁存 PWM 和生成 PM 之前按 seq + pressure_tick 去重；旧样本重现
	// 不能覆盖待发帧，也不能增加丢帧。
	if (s_have_last && sample->sequence == s_last_seq
		&& sample->tick == s_last_sample_tick) {
		return;
	}
	s_have_last = 1;
	s_last_seq = sample->sequence;
	s_last_sample_tick = sample->tick;

	// 只有真正的新样本替换尚未发出的旧帧时，才计一次丢帧。
	if (s_pending.valid) s_drop++;

	s_pending.sample_tick = sample->tick;
	s_pending.seq = sample->sequence;
	s_pending.pressure_01pa = sample->pressure_01pa;
	s_pending.ctrl_tick = now;
	for (u8 i = 0; i < 4; i++) s_pending.pwm[i] = pwm[i];
	s_pending.hb_mm = pm_q16_to_mm(hb_q16);
	s_pending.h_mm = pm_q16_to_mm(h_q16);
	s_pending.vz_mm_s = pm_q16_to_mm(vz_q16);
	s_pending.raw_temp = sample->raw_temp;
	s_pending.temp_tick = sample->temp_tick;
	s_pending.flags = (hb_flags & 0x0Fu)
		| (armed ? 0x10u : 0u)
		| (sample->temp_tick ? 0x20u : 0u);
	s_pending.valid = 1;

	// 立即尝试一次；串口忙则保留到后续控制拍重试。
	if (pm_send()) s_pending.valid = 0;
}

void BaroPwmMeasure_Service(void)
{
	if (s_pending.valid && pm_send()) {
		s_pending.valid = 0;
	}
}

u32 BaroPwmMeasure_GetDrop(void)
{
	return s_drop;
}

#endif /* C_BARO_PWM_MEASURE */
