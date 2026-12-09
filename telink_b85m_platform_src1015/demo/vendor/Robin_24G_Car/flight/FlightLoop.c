#include "FlightLoop.h"
#include <string.h>
#include "FlightConfig.h"
#ifdef FLIGHT_HOST_TEST
extern unsigned int clock_time(void);
#endif
#include "BaroHb.h"
#include "BaroVerticalEstimate.h"
#include "BaroTelemetry.h"
#include "AttitudeTelemetry.h"
#if C_ATT_KP_BENCH
#include "AttitudeKpBench.h"
#endif
#include "RcInput.h"
#include "FlightSafety.h"
#include "UserUart.h"
#include "my_t3488.h"
#include "ImuMeasure.h"
#include "AttitudeEstimate.h"
#ifdef FLIGHT_STARTUP_TEST
static u8 s_replay_att_updated;
#endif
#if C_FLIGHT_BARO_EN
#include "BaroMeasure.h"
#endif

/*
 * 当前 feat/next 链路（已删除闭环控制器）：
 *   64 Hz BaroMeasure → BaroHb（零点/HB）→ BaroVerticalEstimate
 *   （200 Hz 拍更新 5 Hz 高度低通 + 130 点最小二乘垂速）
 *   → 仅保留高度/垂速估计，不生成任何控制量。
 *
 * 每拍实际顺序：
 *   1. 遥控与采样前安全检查：更新超时，失联/指令超时先清四路 PWM；
 *   2. IMU 与姿态估计：读取六轴，更新姿态估计和故障标记；
 *   3. 垂向估计：更新高度/垂速，不做高度闭环；
 *   4. 安全故障判定；
 *   5. 正式输出：始终写四路 0，杆量/解锁/按键都不驱动电机；
 *   6. 气压采样与 B6、ATT 遥测。
 *
 * 旧姿态、角速度、垂向和推力控制已删除，后续新控制器应从本文件
 * “安全故障判定”之后、正式输出之前接入。
 */

// TC32 使用 -fpack-struct；这里逐个把跨模块指针/32 位成员对齐到 4 字节，
// 不能只给 s_fl 整体加 aligned(4)（基址对齐不能修复成员偏移）。
typedef struct __attribute__((aligned(4))) {
	RcInput rc __attribute__((aligned(4)));
	FlightSafety safety __attribute__((aligned(4)));

	AttitudeEstimate attitude __attribute__((aligned(4)));
	ImuMeasure imu __attribute__((aligned(4)));
	s32 rate[3] __attribute__((aligned(4)));
	u32 next_tick __attribute__((aligned(4)));
	u32 retry_tick __attribute__((aligned(4)));
	u32 last_actual __attribute__((aligned(4)));
	u16 max_gap_ms;
	u16 missed_ticks;
	u8 stats_init;
	u8 inited;
} FlightLoopState;

static FlightLoopState s_fl;

// 本轮只维护模式状态和 MODE 文本回显；不产生任何控制量。
static u8 s_flight_mode;
#define MODE_ECHO_QUEUE_LEN 4u
typedef struct {
	u8 boot;   // 1=上电消息，0=K3 切换
	u8 from;
	u8 to;
} ModeEchoEvent;

static ModeEchoEvent s_mode_echo_q[MODE_ECHO_QUEUE_LEN];
static u8 s_mode_echo_head;
static u8 s_mode_echo_tail;

// 手动给定状态与输出；本轮只生成给定，不参与电机输出。
static ManualSetpointState s_manual_sp;
static ManualSetpointOutput s_manual_sp_out;
static AltitudeMcPosControlState s_altitude_control;
static AltitudeMcPosControlOutput s_altitude_out;

static void mode_echo_push(u8 boot, u8 from, u8 to)
{
	u8 next = (u8)((s_mode_echo_tail + 1u) % MODE_ECHO_QUEUE_LEN);

	if (next == s_mode_echo_head) {
		// 队列满时丢弃最旧事件，保留后续切换；正常按键间隔不会触发。
		s_mode_echo_head = (u8)((s_mode_echo_head + 1u)
								% MODE_ECHO_QUEUE_LEN);
	}
	s_mode_echo_q[s_mode_echo_tail].boot = boot;
	s_mode_echo_q[s_mode_echo_tail].from = from;
	s_mode_echo_q[s_mode_echo_tail].to = to;
	s_mode_echo_tail = next;
}

static void mode_echo_toggle(void)
{
	u8 from = s_flight_mode;

	s_flight_mode = (u8)((s_flight_mode == FLIGHT_MODE_STABILIZED)
						 ? FLIGHT_MODE_ALTITUDE
						 : FLIGHT_MODE_STABILIZED);
	mode_echo_push(0, from, s_flight_mode);
}

// 用现有非阻塞 UART 发送；忙时保留当前事件，下一拍继续尝试。
static void mode_echo_service(void)
{
	static const char boot_line[] = "MODE,BOOT,Stabilized\n";
	static const char to_alt_line[] = "MODE,K3,Stabilized,Altitude\n";
	static const char to_stab_line[] = "MODE,K3,Altitude,Stabilized\n";
	const char *line;
	u8 len;

	if (s_mode_echo_head == s_mode_echo_tail) {
		return;
	}
	if (s_mode_echo_q[s_mode_echo_head].boot) {
		line = boot_line;
		len = (u8)(sizeof(boot_line) - 1u);
	} else if (s_mode_echo_q[s_mode_echo_head].to == FLIGHT_MODE_ALTITUDE) {
		line = to_alt_line;
		len = (u8)(sizeof(to_alt_line) - 1u);
	} else {
		line = to_stab_line;
		len = (u8)(sizeof(to_stab_line) - 1u);
	}
	if (UartTrySend((unsigned char *)line, len)) {
		s_mode_echo_head = (u8)((s_mode_echo_head + 1u)
								% MODE_ECHO_QUEUE_LEN);
	}
}

unsigned char FlightLoop_GetMode(void)
{
	return s_flight_mode;
}

const ManualSetpointOutput *FlightLoop_GetManualSetpoint(void)
{
	return &s_manual_sp_out;
}

const AltitudeMcPosControlOutput *FlightLoop_GetAltitudeControl(void)
{
	return &s_altitude_out;
}

// 编译期锁住指针接口的 4 字节地址；若以后增删成员导致偏移变化，构建直接失败。
#define FLIGHT_ALIGN4(expr) ((expr) & 3u)
typedef char flight_align_rc[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, rc)) ? -1 : 1];
typedef char flight_align_safety[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, safety)) ? -1 : 1];
typedef char flight_align_attitude[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, attitude)) ? -1 : 1];
typedef char flight_align_imu[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, imu)) ? -1 : 1];
typedef char flight_align_rate[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, rate)) ? -1 : 1];
typedef char flight_align_rc_cmd[FLIGHT_ALIGN4(__builtin_offsetof(RcInput, cmd)) ? -1 : 1];
typedef char flight_align_rc_pkt[FLIGHT_ALIGN4(__builtin_offsetof(RcInput, pkt_tick)) ? -1 : 1];
typedef char flight_align_event_cmd[FLIGHT_ALIGN4(__builtin_offsetof(RcInputEvent, cmd)) ? -1 : 1];
typedef char flight_align_euler_q[FLIGHT_ALIGN4(__builtin_offsetof(euler_q_t, q)) ? -1 : 1];
typedef char flight_align_euler_t[FLIGHT_ALIGN4(__builtin_offsetof(euler_q_t, t_ms)) ? -1 : 1];
typedef char flight_align_mix_front[(__builtin_offsetof(MotorMixerOutput, front) & 1u) ? -1 : 1];

static void flight_state_reset(void)
{
	int i;

	RcInput_Init(&s_fl.rc);
	FlightSafety_Init(&s_fl.safety);
	ManualSetpoint_Init(&s_manual_sp);
	memset(&s_manual_sp_out, 0, sizeof(s_manual_sp_out));
	AltitudeMcPosControl_Init(&s_altitude_control);
	memset(&s_altitude_out, 0, sizeof(s_altitude_out));

	AttitudeEstimate_Init(&s_fl.attitude);
	s_fl.stats_init = 0;
	s_fl.max_gap_ms = 0;
	s_fl.missed_ticks = 0;
	s_fl.last_actual = 0;
	ImuMeasure_Init(&s_fl.imu);
	for (i = 0; i < 3; i++) {
		s_fl.rate[i] = 0;
	}
}

#if C_FLIGHT_BARO_EN
// 64 Hz 温补压力只用于建立零点和 HB；200 Hz 高度/垂速由
// BaroVerticalEstimate 在控制拍里更新，本版不生成垂向控制量。
static void flight_baro_step(void)
{
	u32 now = clock_time();
	BaroMeasureSample sample;

	if (BaroMeasure_Service(now, s_fl.next_tick)) {
		if (BaroMeasure_GetSample(now, &sample)) {
			u16 pwm[4];

			// 在消费该压力样本的控制拍锁存 FlightSafety 之后的四路实际 PWM，
			// 供线性压力补偿和 HB 使用。
			FlightSafety_GetPwm(&s_fl.safety, pwm);
			BaroHb_OnSample(now, &sample, pwm);
			{
				s32 hb_q16;

				BaroHb_GetQ16(&hb_q16);
				BaroVerticalEstimate_OnSample(sample.tick, sample.sequence, hb_q16,
									BaroHb_GetFlags());
			}
		}
	}
	BaroHb_Service(now);
}
#endif

// 传感器初始化成功后一次性建立模块状态；失败 1s 后重试。
void FlightLoop_Init(void)
{
	u32 now = clock_time();
	u8 rb = 0;
	u8 st;

	if (s_fl.inited) {
		return;
	}
	if ((s32)(now - s_fl.retry_tick) < 0) {
		return;
	}
	s_fl.retry_tick = now + CLOCK_SYS_CLOCK_HZ;

	st = t3488_bench_init(C_GYRO_LPF_SEL, &rb);
	if (st) {
		(void)rb;
		return;
	}

	flight_state_reset();
	s_flight_mode = FLIGHT_MODE_STABILIZED;
	s_mode_echo_head = 0;
	s_mode_echo_tail = 0;
	mode_echo_push(1, FLIGHT_MODE_STABILIZED, FLIGHT_MODE_STABILIZED);
	FlightSafety_InitPwm(&s_fl.safety);

#if C_FLIGHT_BARO_EN
	BaroMeasure_Init(clock_time());
	BaroHb_Init();
	// 200 Hz 高度/垂速估计链：64 Hz HB 入队，200 Hz 每拍更新。
	BaroVerticalEstimate_Init();
	BaroTelemetry_Init(clock_time());
#endif
	now = clock_time();
	AttitudeTelemetry_Init(now);
#if C_ATT_KP_BENCH
	AttitudeKpBench_Init(now);
#endif
	s_fl.next_tick = now + FLIGHT_PERIOD_TICKS;
	s_fl.inited = 1;
	// 初始化完成后立即尝试发上电模式行；UART 忙则由主循环继续重试。
	mode_echo_service();
}

// 收包路径：只消费 0001/0002 安全事件；控制目标不再生成。
void FlightLoop_OnRcPacket(unsigned short thr, unsigned short rot,
						   unsigned short fb, unsigned short lr,
						   unsigned short key)
{
	RcInputEvent ev;
	u32 now = clock_time();
	u8 thr_low, center, stop;

	if (!s_fl.inited) {
		return;
	}
	ev = RcInput_OnPacket(&s_fl.rc, thr, rot, fb, lr, key, now);

	thr_low = (ev.cmd[0] <= MOTOR_ARM_THR_MAX) ? 1 : 0;
	center = (ev.cmd[1] >= -MOTOR_ARM_STICK_MAX
			  && ev.cmd[1] <= MOTOR_ARM_STICK_MAX
			  && ev.cmd[2] >= -MOTOR_ARM_STICK_MAX
			  && ev.cmd[2] <= MOTOR_ARM_STICK_MAX
			  && ev.cmd[3] >= -MOTOR_ARM_STICK_MAX
			  && ev.cmd[3] <= MOTOR_ARM_STICK_MAX) ? 1 : 0;
	stop = FlightSafety_OnKey(&s_fl.safety, ev.key, ev.packet_valid,
							  thr_low, center, AttitudeEstimate_IsReady(&s_fl.attitude),
							  s_fl.rc.link);
	if (stop) {
		// 急停优先：先锁存并写四路 0 PWM。
		FlightSafety_Lock(&s_fl.safety, stop);
		return;
	}
	// K3 短按只在按键沿触发一次；重复射频包由 FlightSafety 去重。
	if (FlightSafety_TakeDemoKey(&s_fl.safety)) {
		mode_echo_toggle();
	}
}

// 采样前安全门：失联/指令超时先把四路写 0，之后才允许读 IMU。
void FlightLoop_PreSampleSafety(void)
{
	if (!s_fl.rc.link) {
		FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_LINK);
	} else if (!s_fl.rc.cmd_ok) {
		FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_CMD);
	}
}

// 正式路径没有闭环控制器：四路输出固定为 0，安全门仍决定是否解锁。
static void flight_zero_output(void)
{
	MotorMixerOutput mix;
	int i;

	mix.front = 0;
	mix.rear = 0;
	mix.left = 0;
	mix.right = 0;
	mix.limited = 0;
	for (i = 0; i < 4; i++) {
		mix.thrust_q16[i] = 0;
	}
	FlightSafety_Apply(&s_fl.safety, &mix);
}

void FlightLoop_Process(void)
{
	// 固定顺序：遥控/安全门 → IMU/姿态 → 垂向估计 → 故障判定
	// → 四路 0 输出 → 气压/UART。
	u32 now, planned;
	u8 att_updated = 0;
	u32 att_dt_ticks = 0;
	s32 h_q16 = 0;
	s32 v_up_q16 = 0;
	u8 vert_valid = 0;
#ifdef FLIGHT_STARTUP_TEST
	s_replay_att_updated = 0;
#endif
	int i;

	if (!s_fl.inited) {
		FlightLoop_Init();
		return;
	}

	now = clock_time();
	if ((s32)(now - s_fl.next_tick) < 0) {
		return;
	}

	planned = s_fl.next_tick;
	s_fl.next_tick = planned + FLIGHT_PERIOD_TICKS;

	if (s_fl.stats_init) {
		u32 gap = now - s_fl.last_actual;
		u16 gap_ms = (u16)((gap + FLIGHT_TICKS_PER_MS / 2)
						   / FLIGHT_TICKS_PER_MS);

		if (gap_ms > s_fl.max_gap_ms) {
			s_fl.max_gap_ms = gap_ms;
		}
	}
	s_fl.last_actual = now;
	s_fl.stats_init = 1;
	if ((u32)(now - planned) >= FLIGHT_PERIOD_TICKS) {
		// 已错过至少一拍：从当前时刻重新排下一拍，不追发补拍。
		s_fl.missed_ticks += (u16)((now - planned) / FLIGHT_PERIOD_TICKS);
		s_fl.next_tick = now + FLIGHT_PERIOD_TICKS;
	}
#if C_ATT_KP_BENCH
	AttitudeKpBench_TickStart(now);
#endif

	RcInput_UpdateTimeouts(&s_fl.rc, now);
	// 必须在下面的 t3488_read_6axis/Euler 之前完成四路清零。
	FlightLoop_PreSampleSafety();

	{
		ImuSample imu;
		u8 read_fail = ImuMeasure_Update(&s_fl.imu, &imu);

		if (read_fail) {
			FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_ATT);
#if C_ATT_KP_BENCH
			AttitudeKpBench_MarkInvalid();
#endif
		} else {
			for (i = 0; i < 3; i++) {
				s_fl.rate[i] = imu.gyro_q10[i];
			}
#if C_ATT_KP_BENCH
			AttitudeKpBench_BeforeEstimate(&s_fl.attitude, now);
			// 台架第 0 组 Kp=2.0；不改变正式估计的 0.5 默认路径。
			att_updated = AttitudeEstimate_UpdateKp(
				&s_fl.attitude, imu.acc_mg, imu.gyro_q10, imu.tick,
				imu.dt_ticks, FLIGHT_ATT_KP_BENCH_0_Q15);
			AttitudeKpBench_AfterEstimate(&s_fl.attitude, &imu,
										  att_updated);
#else
			att_updated = AttitudeEstimate_Update(&s_fl.attitude,
				imu.acc_mg, imu.gyro_q10, imu.tick, imu.dt_ticks);
#endif
			att_dt_ticks = imu.dt_ticks;
			if (att_updated) {
				FlightSafety_NoteAttitude(&s_fl.safety);
			}
		}
	}
#ifdef FLIGHT_STARTUP_TEST
	s_replay_att_updated = att_updated;
#endif

#if C_FLIGHT_BARO_EN
	// 更新高度/垂速估计，并把同拍结果交给手动给定模块。
	{
		u32 sample_tick;

		BaroVerticalEstimate_Step(now);
		vert_valid = BaroVerticalEstimate_GetControl(
			now, &h_q16, &v_up_q16, &sample_tick);
		(void)sample_tick;
	}
#endif

	FlightSafety_UpdateFaults(&s_fl.safety, s_fl.rc.link, s_fl.rc.cmd_ok,
							  att_updated);

	// 生成两种模式的手动给定；给定无效不影响上方 K3 模式切换。
	ManualSetpoint_Update(&s_manual_sp, s_flight_mode, s_fl.rc.cmd,
						  (u8)(s_fl.rc.link && s_fl.rc.cmd_ok),
						  AttitudeEstimate_GetState(&s_fl.attitude),
						  (u8)(att_updated
							   && AttitudeEstimate_IsReady(&s_fl.attitude)),
						  h_q16, v_up_q16, vert_valid,
						  &s_manual_sp_out);

	// 仅在 Altitude 生成垂向加速度；Stabilized 或失效时 valid=0。
	AltitudeMcPosControl_Update(
		&s_altitude_control, (u8)(s_flight_mode == FLIGHT_MODE_ALTITUDE),
		&s_manual_sp_out, h_q16, v_up_q16, vert_valid, att_dt_ticks,
		&s_altitude_out);

	// 当前没有闭环控制器：无论杆量、解锁或按键，四路固定为 0。
	// 后续新控制器从 flight_zero_output() 之前接入。
	flight_zero_output();

#if C_FLIGHT_BARO_EN
	flight_baro_step();
	{
		u16 pwm[4];

		FlightSafety_GetPwm(&s_fl.safety, pwm);
		BaroTelemetry_Service(clock_time(), pwm);
	}
#endif
#if !C_ATT_KP_BENCH
	{
		const euler_q_t *att = NULL;

		// 姿态组帧排在估计之后，给下一拍留出 500 微秒。
		if (att_updated && (s32)(s_fl.next_tick - clock_time())
				>= (s32)(500u * FLIGHT_TICKS_PER_US)) {
			att = AttitudeEstimate_GetState(&s_fl.attitude);
		}
		AttitudeTelemetry_Service(now, att);
	}
#endif
#if C_ATT_KP_BENCH
	AttitudeKpBench_Service(clock_time(), &s_fl.attitude, s_fl.missed_ticks);
	AttitudeKpBench_TickEnd(clock_time());
#endif

	// 排在原有遥测之后发送；UART 忙时保留事件到下一拍。
	mode_echo_service();
}

// 供地面工具读取当前安全状态和调度统计；不改变控制行为。
void FlightLoop_ResetDiagStats(void)
{
	s_fl.stats_init = 0;
	s_fl.max_gap_ms = 0;
	s_fl.missed_ticks = 0;
}

void FlightLoop_GetDiagStatus(u8 *armed, u16 pwm[4], u16 *max_gap_ms,
							  u16 *missed_ticks)
{
	if (armed) {
		*armed = s_fl.safety.armed;
	}
	if (pwm) {
		FlightSafety_GetPwm(&s_fl.safety, pwm);
	}
	if (max_gap_ms) {
		*max_gap_ms = s_fl.max_gap_ms;
	}
	if (missed_ticks) {
		*missed_ticks = s_fl.missed_ticks;
	}
}

#ifdef FLIGHT_STARTUP_TEST
// 仅主机启动路径回归：读取真实 FlightLoop 内部状态。
unsigned char FlightLoop_StartupTestReady(void)
{
	return AttitudeEstimate_IsReady(&s_fl.attitude);
}

unsigned char FlightLoop_StartupTestArmed(void)
{
	return s_fl.safety.armed;
}

unsigned int FlightLoop_StartupTestStillN(void) { return AttitudeEstimate_GetStillN(&s_fl.attitude); }
unsigned int FlightLoop_StartupTestStillTicks(void) { return AttitudeEstimate_GetStillTicks(&s_fl.attitude); }
int FlightLoop_StartupTestLpf(int i) { return s_fl.imu.lpf[i]; }
void FlightLoop_StartupTestPwm(unsigned short out[4])
{
	FlightSafety_GetPwm(&s_fl.safety, out);
}
#endif

#ifdef FLIGHT_ORDER_TEST
// 仅主机顺序回归使用：建立最小可运行状态，不启动 IMU/PWM 采样。
void FlightLoop_OrderTestReset(void)
{
	RcInput_Init(&s_fl.rc);
	FlightSafety_Init(&s_fl.safety);
	ManualSetpoint_Init(&s_manual_sp);
	memset(&s_manual_sp_out, 0, sizeof(s_manual_sp_out));
	AltitudeMcPosControl_Init(&s_altitude_control);
	memset(&s_altitude_out, 0, sizeof(s_altitude_out));
	FlightSafety_InitPwm(&s_fl.safety);
	s_fl.attitude.att.ready = 1;
	s_fl.rc.link = 1;
	s_fl.rc.cmd_ok = 1;
	s_fl.inited = 1;
}

void FlightLoop_OrderTestSetRc(unsigned char link, unsigned char cmd_ok)
{
	s_fl.rc.link = link;
	s_fl.rc.cmd_ok = cmd_ok;
}
#endif

#ifdef FLIGHT_STARTUP_TEST
unsigned char FlightLoop_StartupTestAttUpdated(void) { return s_replay_att_updated; }
unsigned char FlightLoop_StartupTestLockReason(void) { return s_fl.safety.reason; }
void FlightLoop_StartupTestGyro(int out[3])
{
	out[0] = s_fl.rate[0]; out[1] = s_fl.rate[1]; out[2] = s_fl.rate[2];
}
void FlightLoop_StartupTestQ(int out[4])
{
	const euler_q_t *q = AttitudeEstimate_GetState(&s_fl.attitude);
	out[0] = q->q[0]; out[1] = q->q[1];
	out[2] = q->q[2]; out[3] = q->q[3];
}
#endif
