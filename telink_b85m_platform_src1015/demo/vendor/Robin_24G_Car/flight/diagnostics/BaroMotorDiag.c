#include "FlightConfig.h"

#if C_BARO64_MOTOR_DIAG
#include "BaroMotorDiag.h"
#include "UserUart.h"

/*
 * PM 帧：
 *   PM,sample_tick_hex,seq,pressure_01pa,ctrl_tick_hex,
 *      pwm0,pwm1,pwm2,pwm3,hb_mm,h_mm,vz_mm_s,age_us,drop,flags
 *
 * - sample_tick / seq 来自 BaroMeasure 的新有效样本；
 * - pressure_01pa 为温补压力，单位 0.1 Pa；
 * - ctrl_tick 是取四路 PWM 的控制拍；正常与样本同拍，串口忙重试时
 *   会晚若干拍，age_us 给出 ctrl_tick - sample_tick；
 * - PWM 是 FlightSafety_Apply 之后的四路实际输出；
 * - flags 低 4 位为 B6 状态，bit4 为已解锁；drop 为累计丢样本帧数。
 */
typedef struct {
	u32 sample_tick;
	u32 seq;
	s32 pressure_01pa;
	s16 hb_mm;
	s16 h_mm;
	s32 vz_mm_s;
	u8 est_flags;
	u8 valid;
} BaroMotorPending;

static BaroMotorPending s_pending;
static u32 s_drop;
static u32 s_marker_tick;
static u32 s_marker_seq;
static u8 s_marker_pending;
static char s_frame[104];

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

static u8 pm_send(u32 now, const u16 pwm[4], u8 armed)
{
	char *p = pm_put_str(s_frame, "PM,");
	u32 age_ticks = now - s_pending.sample_tick;
	u32 age_us;
	u8 flags;

	// tick 回绕时按刚采样处理，避免无符号差变成很大的年龄。
	if (age_ticks > 0x80000000u) age_ticks = 0;
	age_us = age_ticks / FLIGHT_TICKS_PER_US;
	flags = s_pending.est_flags & 0x0Fu;
	if (armed) flags |= 0x10u;

	p = pm_put_hex32(p, s_pending.sample_tick);
	*p++ = ',';
	p = pm_put_u32(p, s_pending.seq);
	*p++ = ',';
	p = pm_put_s32(p, s_pending.pressure_01pa);
	*p++ = ',';
	p = pm_put_hex32(p, now);
	*p++ = ',';
	for (u8 i = 0; i < 4; i++) {
		p = pm_put_u32(p, pwm[i]);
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
	p = pm_put_u32(p, flags);
	*p++ = '\n';
	*p = 0;

	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

static u8 pm_send_marker(void)
{
	char *p = pm_put_str(s_frame, "MK,");

	p = pm_put_hex32(p, s_marker_tick);
	*p++ = ',';
	p = pm_put_u32(p, s_marker_seq);
	*p++ = '\n';
	*p = 0;

	return UartTrySend((unsigned char *)s_frame,
					   (unsigned char)(p - s_frame));
}

void BaroMotorDiag_Init(void)
{
	s_pending.sample_tick = 0;
	s_pending.seq = 0;
	s_pending.pressure_01pa = 0;
	s_pending.hb_mm = 0;
	s_pending.h_mm = 0;
	s_pending.vz_mm_s = 0;
	s_pending.est_flags = 0;
	s_pending.valid = 0;
	s_drop = 0;
	s_marker_tick = 0;
	s_marker_seq = 0;
	s_marker_pending = 0;
}

void BaroMotorDiag_OnSample(u32 sample_tick, u32 seq, s32 pressure_01pa,
							s32 hb_mm, s32 h_mm, s32 vz_mm_s,
							u8 est_flags)
{
	// 上一帧还没发出就来了新样本：旧样本帧作废并累计丢帧。
	if (s_pending.valid) s_drop++;

	s_pending.sample_tick = sample_tick;
	s_pending.seq = seq;
	s_pending.pressure_01pa = pressure_01pa;
	s_pending.hb_mm = (s16)hb_mm;
	s_pending.h_mm = (s16)h_mm;
	s_pending.vz_mm_s = vz_mm_s;
	s_pending.est_flags = est_flags;
	s_pending.valid = 1;
}

void BaroMotorDiag_OnKey(u32 now)
{
	// K3 短按只作为 UART 时间标记；不改变手动油门或混控。
	s_marker_tick = now;
	s_marker_seq++;
	s_marker_pending = 1;
}

void BaroMotorDiag_Service(u32 now, const u16 pwm[4], u8 armed)
{
	if (!s_pending.valid && !s_marker_pending) return;

	// 标记帧优先，保证台架动作时间点尽快落到串口；PM 下一拍再发。
	if (s_marker_pending) {
		if (pm_send_marker()) s_marker_pending = 0;
		return;
	}

	if (pm_send(now, pwm, armed)) {
		s_pending.valid = 0;
	}
	// 串口忙则保留待发帧，下一控制拍继续尝试；帧内 ctrl_tick/age_us
	// 会记录实际取 PWM 的控制拍，便于和 sample_tick 对齐。
}

#endif /* C_BARO64_MOTOR_DIAG */
