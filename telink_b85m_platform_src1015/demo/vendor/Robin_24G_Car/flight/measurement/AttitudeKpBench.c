/*
 * AttitudeKpBench.c
 *
 * 姿态估计 Kp 在线对比固件：
 *   - Kp=0.5 组直接复用 FlightLoop 的基线 AttitudeEstimate；
 *   - Kp=1.0/2.0 两组用独立 euler_q_t 状态，从基线初始化完成的同一姿态出发；
 *   - 每个 200 Hz 采样拍只读一次 IMU，三组使用同一组校准加速度/陀螺和同一 dt；
 *   - 三组滤波 200 Hz 更新，20 Hz 非阻塞回传一条 ATTK 二进制帧；
 *   - 电机输出由 FlightLoop 在该构建下强制为 0。
 *
 * ATTK v2/v3 帧（小端）：
 *   v2 头 'A','T','K',0x02，95 字节；带桨 v3 头 0x03，104 字节。
 *   下面偏移为 v2；v3 在 [93..94] long_gaps 之后追加 [95..102] pwm[4]、[103] armed。
 *   [4..7]   u32 tick（IMU 样本时间戳，24 MHz）
 *   [8..11]  u32 dt_us（实际采样间隔，解决 65535 µs 回绕）
 *   [12]     u8 valid（bit0..2 三组，bit3 本拍 IMU 样本有效）
 *   [13..18] s16 acc_mg[3]
 *   [19..24] s16 gyro_q10[3]
 *   [25..72] s32 q[3][4]（Q15，w/x/y/z）
 *   [73..84] s32 kp_q15[3]（16384/32768/65536）
 *   [85..86] u16 skip（调度跳拍）
 *   [87..88] u16 uart_drop
 *   [89..90] u16 tick_max_us
 *   [91..92] u16 seq
 *   [93..94] u16 long_gaps（累计长间隔次数）
 */
#include "FlightConfig.h"

#if C_ATT_KP_BENCH

#include "AttitudeKpBench.h"

extern volatile unsigned char uart_send_end;
extern unsigned int clock_time(void);
u8 UartTrySend(unsigned char *dat, unsigned char len);
#ifndef FLIGHT_HOST_TEST
unsigned char *UartIdleTxBuffer(void);
#else
static unsigned char s_frame[128];
#endif

#define ATT_KP_BENCH_FRAME_TICKS  (200u / ATT_KP_BENCH_HZ)

static euler_q_t s_att1;        // Kp=1.0
static euler_q_t s_att2;        // Kp=2.0
static u8 s_extras_ready;

static u32 s_pre_dt_rem;
static u8 s_pre_ready;

static u32 s_tick;
static u32 s_dt_us;
static u16 s_long_gaps;
static u8 s_valid;
static s16 s_acc[3];
static s16 s_gyro[3];

static u16 s_skip;
static u16 s_last_missed;
static u16 s_uart_drop;
static u16 s_tick_max_us;
static u16 s_seq;
#if C_ATT_KP_MOTOR_ON
static u16 s_pwm[4];
static u8 s_armed;
#endif

static u8 s_frame_ticks;
static u32 s_tick_start;
static u8 s_have_tick_start;

static unsigned char *put_u16(unsigned char *p, u16 v)
{
	*p++ = (unsigned char)(v & 0xFFu);
	*p++ = (unsigned char)((v >> 8) & 0xFFu);
	return p;
}

static unsigned char *put_s16(unsigned char *p, s16 v)
{
	return put_u16(p, (u16)v);
}

static unsigned char *put_u32(unsigned char *p, u32 v)
{
	*p++ = (unsigned char)(v & 0xFFu);
	*p++ = (unsigned char)((v >> 8) & 0xFFu);
	*p++ = (unsigned char)((v >> 16) & 0xFFu);
	*p++ = (unsigned char)((v >> 24) & 0xFFu);
	return p;
}

static unsigned char *put_s32(unsigned char *p, s32 v)
{
	return put_u32(p, (u32)v);
}

static void frame_drop(void)
{
	if (s_uart_drop < 0xFFFFu) {
		s_uart_drop++;
	}
}

static void send_frame(const AttitudeEstimate *base)
{
	unsigned char *p;
	unsigned char *start;
	u32 n;
	u8 i;

#ifdef FLIGHT_HOST_TEST
	p = s_frame;
#else
	p = UartIdleTxBuffer();
	if (!p) {
		frame_drop();
		return;
	}
#endif
	start = p;
	*p++ = (unsigned char)'A';
	*p++ = (unsigned char)'T';
	*p++ = (unsigned char)'K';
#if C_ATT_KP_MOTOR_ON
	*p++ = 0x03u;
#else
	*p++ = 0x02u;
#endif
	p = put_u32(p, s_tick);
	p = put_u32(p, s_dt_us);
	*p++ = s_valid;
	for (i = 0; i < 3; i++) {
		p = put_s16(p, s_acc[i]);
	}
	for (i = 0; i < 3; i++) {
		p = put_s16(p, s_gyro[i]);
	}
	for (i = 0; i < 4; i++) {
		p = put_s32(p, base->att.q[i]);
	}
	for (i = 0; i < 4; i++) {
		p = put_s32(p, s_att1.q[i]);
	}
	for (i = 0; i < 4; i++) {
		p = put_s32(p, s_att2.q[i]);
	}
	p = put_s32(p, (s32)FLIGHT_ATT_KP_BENCH_0_Q15);
	p = put_s32(p, (s32)FLIGHT_ATT_KP_BENCH_1_Q15);
	p = put_s32(p, (s32)FLIGHT_ATT_KP_BENCH_2_Q15);
	p = put_u16(p, s_skip);
	p = put_u16(p, s_uart_drop);
	p = put_u16(p, s_tick_max_us);
	p = put_u16(p, s_seq);
	p = put_u16(p, s_long_gaps);
#if C_ATT_KP_MOTOR_ON
	for (i = 0; i < 4; i++) {
		p = put_u16(p, s_pwm[i]);
	}
	*p++ = s_armed;
#endif
	n = (u32)(p - start);
	if (n != ATT_KP_BENCH_FRAME_LEN) {
		frame_drop();
		return;
	}
	if (!UartTrySend(start, (unsigned char)n)) {
		frame_drop();
		return;
	}
	if (s_seq < 0xFFFFu) {
		s_seq++;
	}
}

void AttitudeKpBench_Init(u32 now)
{
	u8 i;

	Euler_Reset(&s_att1);
	Euler_Reset(&s_att2);
	s_extras_ready = 0;
	s_pre_dt_rem = 0;
	s_pre_ready = 0;
	s_tick = now;
	s_dt_us = 0;
	s_valid = 0;
	s_skip = 0;
	s_last_missed = 0;
	s_uart_drop = 0;
	s_tick_max_us = 0;
	s_seq = 0;
	s_long_gaps = 0;
#if C_ATT_KP_MOTOR_ON
	s_armed = 0;
	for (i = 0; i < 4; i++) {
		s_pwm[i] = 0;
	}
#endif
	s_frame_ticks = 0;
	s_tick_start = now;
	s_have_tick_start = 0;
	for (i = 0; i < 3; i++) {
		s_acc[i] = 0;
		s_gyro[i] = 0;
	}
}

void AttitudeKpBench_BeforeEstimate(const AttitudeEstimate *base, u32 now)
{
	(void)now;
	if (!base) {
		return;
	}
	s_pre_dt_rem = base->dt_rem;
	s_pre_ready = base->att.ready;
}

void AttitudeKpBench_AfterEstimate(const AttitudeEstimate *base,
								   const ImuSample *imu, u8 base_updated)
{
	u32 dt_ticks;
	u32 dt_100us = 0;
	u8 ok1 = 0;
	u8 ok2 = 0;
	u8 i;

	if (!base || !imu) {
		AttitudeKpBench_MarkInvalid();
		return;
	}
	dt_ticks = imu->dt_ticks;

	// 断采判定与就绪状态无关：静止初始化期间的长间隔也要计入，
	// 否则初始化阶段发生的断采会在累计计数里漏记。
	if (dt_ticks > (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US) {
		dt_100us = 0;
		if (s_long_gaps < 0xFFFFu) {
			s_long_gaps++;
		}
		// 已就绪的独立状态与 0.5 基线一样清除上一拍陀螺积分端点；
		// 下一拍恢复时只用当前角速度作为首个端点。
		if (s_extras_ready) {
			s_att1.have_prev = 0;
			s_att2.have_prev = 0;
		}
	}

	// 基线初始化完成的那一拍：把同一姿态复制给两组独立状态。
	// 之后两组不再重复静止窗口，只沿用基线的初始姿态和同一拍输入。
	if (!s_pre_ready) {
		if (base->att.ready) {
			s_att1 = base->att;
			s_att2 = base->att;
			s_extras_ready = 1;
		}
	} else if (dt_ticks <= (u32)C_ATT_MAX_GAP_100US * FLIGHT_TICKS_PER_100US) {
		u32 rem = s_pre_dt_rem + dt_ticks;

		dt_100us = rem / FLIGHT_TICKS_PER_100US;
	}

	if (s_extras_ready && dt_100us > 0) {
		ok1 = Euler_UpdateKp(&s_att1, imu->acc_mg, imu->gyro_q10,
							 (s32)dt_100us, imu->tick / FLIGHT_TICKS_PER_MS,
							 FLIGHT_ATT_KP_BENCH_1_Q15);
		ok2 = Euler_UpdateKp(&s_att2, imu->acc_mg, imu->gyro_q10,
							 (s32)dt_100us, imu->tick / FLIGHT_TICKS_PER_MS,
							 FLIGHT_ATT_KP_BENCH_2_Q15);
	}

	s_valid = 0x08u;        // 本拍 IMU 样本有效
	if (base->att.ready && base_updated) {
		s_valid |= 0x01u;
	}
	if (s_extras_ready && ok1) {
		s_valid |= 0x02u;
	}
	if (s_extras_ready && ok2) {
		s_valid |= 0x04u;
	}

	for (i = 0; i < 3; i++) {
		s_acc[i] = (s16)imu->acc_mg[i];
		s_gyro[i] = (s16)imu->gyro_q10[i];
	}
	s_tick = imu->tick;
	s_dt_us = dt_ticks / FLIGHT_TICKS_PER_US;
}

void AttitudeKpBench_MarkInvalid(void)
{
	s_valid = 0;
	s_dt_us = 0;
}

void AttitudeKpBench_TickStart(u32 now)
{
	s_tick_start = now;
	s_have_tick_start = 1;
}

void AttitudeKpBench_Service(u32 now, const AttitudeEstimate *base,
							 u16 missed_ticks)
{
	u16 delta = (u16)(missed_ticks - s_last_missed);

	if (s_skip < 0xFFFFu - delta) {
		s_skip += delta;
	} else {
		s_skip = 0xFFFFu;
	}
	s_last_missed = missed_ticks;

	if (s_frame_ticks >= ATT_KP_BENCH_FRAME_TICKS) {
		s_frame_ticks = 0;
		if (base) {
			send_frame(base);
		}
	}
	s_frame_ticks++;
	(void)now;
}

void AttitudeKpBench_TickEnd(u32 now)
{
	u32 us;

	if (!s_have_tick_start) {
		return;
	}
	s_have_tick_start = 0;
	us = (now - s_tick_start) / FLIGHT_TICKS_PER_US;
	if (us > 0xFFFFu) {
		us = 0xFFFFu;
	}
	if ((u16)us > s_tick_max_us) {
		s_tick_max_us = (u16)us;
	}
}

u32 AttitudeKpBench_GetUartDrop(void) { return s_uart_drop; }
u16 AttitudeKpBench_GetSeq(void) { return s_seq; }
u16 AttitudeKpBench_GetSkip(void) { return s_skip; }
u16 AttitudeKpBench_GetTickMaxUs(void) { return s_tick_max_us; }
u16 AttitudeKpBench_GetLongGaps(void) { return s_long_gaps; }
#if C_ATT_KP_MOTOR_ON
void AttitudeKpBench_SetPwm(const u16 pwm[4], u8 armed)
{
	u8 i;

	for (i = 0; i < 4; i++) {
		s_pwm[i] = pwm[i];
	}
	s_armed = armed ? 1u : 0u;
}
#endif

u8 AttitudeKpBench_GetHavePrev(void)
{
	return (u8)((s_att1.have_prev ? 0x01u : 0u)
				| (s_att2.have_prev ? 0x02u : 0u));
}

#endif /* C_ATT_KP_BENCH */
