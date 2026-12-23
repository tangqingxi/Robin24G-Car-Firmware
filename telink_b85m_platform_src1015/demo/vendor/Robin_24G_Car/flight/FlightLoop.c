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
#include "MotorPwmSetpoint.h"
#include "UserUart.h"
#include "my_t3488.h"
#include "ImuMeasure.h"
#include "AttitudeEstimate.h"
#ifdef FLIGHT_STARTUP_TEST
static u8 s_replay_att_updated;
static u8 s_test_outer, s_test_target;
#endif
#if C_FLIGHT_BARO_EN
#include "BaroMeasure.h"
#endif

/*
 * 飞控主链路（feat/next）：
 *   64 Hz（15.625 ms）气压采样 → 零点/HB → 垂向高度与垂速估计；
 *   200 Hz（5 ms）控制拍生成手动/高度给定、统一姿态与推力给定、
 *   目标机体角速度、三轴目标力矩、四路目标推力和四路 PWM。
 *
 * 每个控制拍的实际顺序：
 *   1. 遥控与采样前安全门：更新链路/指令超时；失联或指令超时先清四路 PWM；
 *   2. IMU 与姿态估计：读取六轴，更新姿态估计和故障标记；
 *   3. 垂向估计：用同拍气压样本更新高度、垂速；
 *   4. 安全故障判定：失联、指令超时、姿态未更新统一上锁；
 *   5. 控制链：手动给定 → Altitude 垂向 P–PID → 统一姿态/推力给定
 *      → 姿态外环 → 角速度内环 → 控制分配 → 推力转 PWM；
 *   6. 正式输出：经安全门写入四路 PWM；上锁时强制为 0；
 *   7. 气压采样与 B6、ATT 遥测。
 */

// TC32 使用 -fpack-struct 打包结构体；跨模块传递的 32 位成员和数组必须逐个
// 对齐到 4 字节。只给 s_fl 整体加 aligned(4) 不够，因为基址对齐不能修复
// 后续成员的偏移；下面的编译期断言会锁住这些偏移。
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

// 当前飞行模式：ManualSetpoint 与 Altitude 控制器按它选择分支。
// 另维护一个小的 MODE 文本回显队列，供地面工具观察上电和 K3 切换。
static u8 s_flight_mode;
#define MODE_ECHO_QUEUE_LEN 4u
typedef struct {
	u8 boot;   // 1=上电消息，0=K3 短按切换
	u8 from;   // 切换前模式
	u8 to;     // 切换后模式
} ModeEchoEvent;

static ModeEchoEvent s_mode_echo_q[MODE_ECHO_QUEUE_LEN];
static u8 s_mode_echo_head;
static u8 s_mode_echo_tail;

// 手动给定、垂向控制、姿态/角速度控制和控制分配的状态与输出。
// 这些给定逐级传递到四路 PWM，再由 FlightSafety_Apply 写入硬件。
// 基准拍 5 ms。偶数拍更新姿态，奇数拍运行角度环，第 1 拍刷新慢速给定。
static struct {
	u32 estimate_tick, target_tick;
	u8 phase, estimate_ok, target_ok, vert_valid;
} s_schedule __attribute__((aligned(4)));
static ManualSetpointState s_manual_sp;
static ManualSetpointOutput s_manual_sp_out;
static AltitudeMcPosControlState s_altitude_control;
static AltitudeMcPosControlOutput s_altitude_out;
static AttitudeThrustSetpointOutput s_att_thrust_out;
static McAttControlOutput s_mc_att_out;
static McRateControlState s_mc_rate;
static McRateControlOutput s_mc_rate_out;
static ControlAllocatorOutput s_alloc_out;
static u8 s_pwm_output_started;  // 解锁后油门首次抬起的输出许可
static u8 s_alt_hold_valid;      // 短时气压缺样时保留的垂向加速度是否有效
static s32 s_alt_hold_acc_q16;   // 最近一次有效的垂向加速度给定，单位 m/s²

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

	// 每次模式切换都丢弃上一模式的垂向保持量：
	// 从 Stabilized 立即进入 Altitude 时，估计未就绪必须保持零输出。
	s_alt_hold_valid = 0;
	s_alt_hold_acc_q16 = 0;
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

const AttitudeThrustSetpointOutput *FlightLoop_GetAttitudeThrustSetpoint(void)
{
	return &s_att_thrust_out;
}

const McAttControlOutput *FlightLoop_GetMcAttControl(void)
{
	return &s_mc_att_out;
}

const McRateControlOutput *FlightLoop_GetMcRateControl(void)
{
	return &s_mc_rate_out;
}

const ControlAllocatorOutput *FlightLoop_GetControlAllocator(void)
{
	return &s_alloc_out;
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
	memset(&s_schedule, 0, sizeof(s_schedule));
	ManualSetpoint_Init(&s_manual_sp);
	memset(&s_manual_sp_out, 0, sizeof(s_manual_sp_out));
	AltitudeMcPosControl_Init(&s_altitude_control);
	memset(&s_altitude_out, 0, sizeof(s_altitude_out));
	memset(&s_att_thrust_out, 0, sizeof(s_att_thrust_out));
	memset(&s_mc_att_out, 0, sizeof(s_mc_att_out));
	McRateControl_Init(&s_mc_rate);
	memset(&s_mc_rate_out, 0, sizeof(s_mc_rate_out));
	memset(&s_alloc_out, 0, sizeof(s_alloc_out));
	s_pwm_output_started = 0;
	s_alt_hold_valid = 0;
	s_alt_hold_acc_q16 = 0;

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
// 64 Hz 温补压力样本用于建立零点和 HB；高度与垂速由垂向估计器
// 在 200 Hz 控制拍中更新，随后供手动给定和 Altitude 控制器使用。
static void flight_baro_step(void)
{
	u32 now = clock_time();
	BaroMeasureSample sample;

	if (BaroMeasure_Service(now, s_fl.next_tick)) {
		if (BaroMeasure_GetSample(now, &sample)) {
			u16 pwm[4];

			// 在消费该压力样本的控制拍读取四路实际 PWM（已经过安全门），
			// 供线性压力补偿和 HB 使用；上锁时读到的就是 0。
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

// 传感器初始化成功后一次性建立各模块状态；失败后 1 s（CLOCK_SYS_CLOCK_HZ 个 tick）重试。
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
	// 高度/垂速估计：64 Hz 的 HB 样本入队，200 Hz 控制拍逐拍更新。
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
	// 初始化完成后立即尝试发送上电模式行；UART 忙时事件留在队列，下一拍重试。
	mode_echo_service();
}

// 收包路径：消费 0001 急停、0002 解锁和 0004 K3 短按三类按键事件。
// 杆量先解码进 RcInput，控制目标统一由 200 Hz 控制拍生成，不在收包中断里计算。
void FlightLoop_OnRcPacket(unsigned short thr, unsigned short rot,
						   unsigned short fb, unsigned short lr,
						   unsigned short key)
{
	RcInputEvent ev;
	u32 now = clock_time();
	u8 thr_low, center, stop, was_armed;

	if (!s_fl.inited) {
		return;
	}
	ev = RcInput_OnPacket(&s_fl.rc, thr, rot, fb, lr, key, now);

	// 解锁条件：油门杆低于 -250（约 81% 下拉行程），且偏航/俯仰/横滚
	// 三轴都在 ±45 杆量内。杆量满行程为 ±307，中位 0。
	thr_low = (ev.cmd[0] <= MOTOR_ARM_THR_MAX) ? 1 : 0;
	center = (ev.cmd[1] >= -MOTOR_ARM_STICK_MAX
			  && ev.cmd[1] <= MOTOR_ARM_STICK_MAX
			  && ev.cmd[2] >= -MOTOR_ARM_STICK_MAX
			  && ev.cmd[2] <= MOTOR_ARM_STICK_MAX
			  && ev.cmd[3] >= -MOTOR_ARM_STICK_MAX
			  && ev.cmd[3] <= MOTOR_ARM_STICK_MAX) ? 1 : 0;
	was_armed = s_fl.safety.armed;
	stop = FlightSafety_OnKey(&s_fl.safety, ev.key, ev.packet_valid,
							  thr_low, center, AttitudeEstimate_IsReady(&s_fl.attitude),
							  s_fl.rc.link);
	if (stop) {
		// 急停优先：立即清输出许可、上锁并写四路 0 PWM。
		s_pwm_output_started = 0;
		FlightSafety_Lock(&s_fl.safety, stop);
		McRateControl_Init(&s_mc_rate);
		return;
	}
	if (!was_armed && s_fl.safety.armed) {
		s_schedule.target_ok = 0;
		ManualSetpoint_Init(&s_manual_sp);
		AltitudeMcPosControl_Init(&s_altitude_control);
		s_alt_hold_valid = 0;
		McRateControl_Init(&s_mc_rate);
		// 每次重新解锁都从“尚未开始输出”开始，不能沿用上一段许可。
		s_pwm_output_started = 0;
	}
	// K3 短按只在 0004 的上升沿记录一次；重复射频包由 FlightSafety 去重，
	// 这里取走事件后切换模式，模式切换本身不要求已解锁。
	if (FlightSafety_TakeDemoKey(&s_fl.safety)) {
		mode_echo_toggle();
	}
}

// 采样前安全门：链路失联（超过 500 ms）或指令超时（超过 200 ms）时，
// 先上锁并把四路写 0，然后才允许读取 IMU 和更新姿态。
void FlightLoop_PreSampleSafety(void)
{
	if (!s_fl.rc.link) {
		s_pwm_output_started = 0;
		FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_LINK);
	} else if (!s_fl.rc.cmd_ok) {
		s_pwm_output_started = 0;
		FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_CMD);
	}
}

/*
 * 四路目标推力 → PWM → 安全门。
 *
 * 解锁后先保持零输出，直到油门第一次高于解锁时的低油门阈值，
 * 避免 Altitude 解锁瞬间把已有悬停推力直接送给电机。急停或其他
 * 上锁事件在收包/安全门处立即清除该许可，不等下一控制拍；重新解锁
 * 必须再次抬起油门。开始输出后，低油门仍按正常下降指令处理。
 */
static void flight_output(void)
{
	MotorMixerOutput mix;
	u8 conv_ok;

	conv_ok = MotorPwmSetpoint_Update(&s_alloc_out,
									  s_att_thrust_out.T_d_q16, &mix);
	if (!s_fl.safety.armed) {
		s_pwm_output_started = 0;
	} else if (!s_pwm_output_started && conv_ok
			   && s_fl.rc.cmd[0] > MOTOR_ARM_THR_MAX) {
		s_pwm_output_started = 1;
	}
	if (!s_pwm_output_started) {
		mix.front = 0;
		mix.rear = 0;
		mix.left = 0;
		mix.right = 0;
		mix.limited = 1;
	}
	FlightSafety_Apply(&s_fl.safety, &mix);
}

void FlightLoop_Process(void)
{
	// 固定顺序：遥控/安全门 → IMU/姿态 → 垂向估计 → 故障判定
	// → 手动/高度/姿态推力给定 → 姿态/角速度控制 → 控制分配
	// → 推力转 PWM → 安全门输出 → 遥测。
	// 控制拍周期 FLIGHT_PERIOD_TICKS 对应 200 Hz，即 5 ms。
	u32 now, planned;
	u8 att_updated = 0, att_ok, refresh, phase;
	u32 target_dt;
	u32 att_dt_ticks = 0;
	s32 h_q16 = 0;
	s32 v_up_q16 = 0;
	u8 vert_valid = 0;
	u32 vert_sample_tick = 0;
#ifdef FLIGHT_STARTUP_TEST
	s_replay_att_updated = 0;
	s_test_outer = s_test_target = 0;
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

	phase = s_schedule.phase;
	s_schedule.phase = (phase + 1u) & 3u;
	planned = s_fl.next_tick;
	s_fl.next_tick = planned + FLIGHT_PERIOD_TICKS;

	if (s_fl.stats_init) {
		// 相邻两次实际控制拍的间隔，四舍五入到毫秒；仅用于地面诊断，
		// 不参与调度或控制。正常值应接近 5 ms。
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
			s_schedule.estimate_ok = 0;
			s_pwm_output_started = 0;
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
			// 启动静置检测仍逐样本执行。进入运行态后用两次融合之间的真实时间。
			if (!(phase & 1u) || !s_schedule.estimate_ok ||
				imu.tick - s_schedule.estimate_tick > C_ATT_MAX_UPDATE_DT_100US * FLIGHT_TICKS_PER_100US) {
				u32 dt = s_schedule.estimate_ok ? imu.tick - s_schedule.estimate_tick : imu.dt_ticks;
				att_updated = AttitudeEstimate_Update(&s_fl.attitude,
					imu.acc_mg, imu.gyro_q10, imu.tick, dt);
				s_schedule.estimate_ok = att_updated;
				s_schedule.estimate_tick = imu.tick;
			}
#endif
#if C_ATT_KP_BENCH
			s_schedule.estimate_ok = att_updated;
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
	BaroVerticalEstimate_Step(now);
	vert_valid = BaroVerticalEstimate_GetControl(
		now, &h_q16, &v_up_q16, &vert_sample_tick);
#endif

	// 安全故障判定：优先报失联，其次指令超时；姿态从未就绪时记上电锁定，
	// 已就绪后突然停更记姿态故障。锁定会立即清 armed 并写四路 0。
	att_ok = s_schedule.estimate_ok && AttitudeEstimate_IsReady(&s_fl.attitude);
	FlightSafety_UpdateFaults(&s_fl.safety, s_fl.rc.link, s_fl.rc.cmd_ok,
							  att_ok);
	if (!s_fl.safety.armed) {
		s_pwm_output_started = 0;
	}

	// 急停、失联、姿态故障、切换模式和高度失效均不能等到下一慢拍。
	refresh = !att_ok || !s_fl.rc.link || !s_fl.rc.cmd_ok ||
		!s_schedule.target_ok || s_manual_sp_out.mode != s_flight_mode ||
		(s_flight_mode == FLIGHT_MODE_ALTITUDE &&
		 (vert_valid != s_schedule.vert_valid ||
		  (s_alt_hold_valid && !vert_valid &&
		   now - vert_sample_tick > (u32)C_BARO_MAX_AGE_MS * FLIGHT_TICKS_PER_MS)));
	if (refresh || phase == 1u) {
#ifdef FLIGHT_STARTUP_TEST
		s_test_target = 1;
#endif
		target_dt = s_schedule.target_ok ? now - s_schedule.target_tick : 4u * FLIGHT_PERIOD_TICKS;
		s_schedule.target_tick = now;
		s_schedule.vert_valid = vert_valid;
		s_schedule.target_ok = att_ok && s_fl.rc.link && s_fl.rc.cmd_ok;
		ManualSetpoint_Update(&s_manual_sp, s_flight_mode, s_fl.rc.cmd,
							  (u8)(s_fl.rc.link && s_fl.rc.cmd_ok),
							  AttitudeEstimate_GetState(&s_fl.attitude),
							  att_ok,
							  h_q16, v_up_q16, vert_valid,
							  &s_manual_sp_out);

		/*
		 * 只有 Altitude 模式运行垂向 P–PID。已经处于 Altitude 且只是短时
		 * 气压缺样时，暂停垂向 PID，保留最近一次有效的垂向加速度给定，
		 * 姿态和角速度控制继续运行；缺样超过原有 2.5 s 上限则不再保持。
		 * Stabilized 模式、给定失效或最终超时时输出 valid=0。
		 */
		{
			u32 agemax = (u32)C_BARO_MAX_AGE_MS * FLIGHT_TICKS_PER_MS;
			u8 alt_hold = (u8)(s_flight_mode == FLIGHT_MODE_ALTITUDE
							   && !vert_valid && s_alt_hold_valid
							   && (u32)(now - vert_sample_tick) <= agemax);

			if (s_flight_mode != FLIGHT_MODE_ALTITUDE) {
				s_alt_hold_valid = 0;
				AltitudeMcPosControl_Update(&s_altitude_control, 0,
											&s_manual_sp_out, h_q16, v_up_q16,
											vert_valid, target_dt,
											&s_altitude_out);
			} else if (alt_hold) {
				// 暂停 PID 状态更新，喂给姿态/推力链的仍是最近有效加速度。
				s_altitude_out.valid = 1;
				s_altitude_out.a_altz_d_q16 = s_alt_hold_acc_q16;
			} else {
				AltitudeMcPosControl_Update(&s_altitude_control, 1,
											&s_manual_sp_out, h_q16, v_up_q16,
											vert_valid, target_dt,
											&s_altitude_out);
				if (vert_valid && s_altitude_out.valid) {
					s_alt_hold_valid = 1;
					s_alt_hold_acc_q16 = s_altitude_out.a_altz_d_q16;
				} else {
					s_alt_hold_valid = 0;
				}
			}
		}

		AttitudeThrustSetpoint_Update(s_flight_mode, &s_manual_sp_out,
			&s_altitude_out, AttitudeEstimate_GetState(&s_fl.attitude), &s_att_thrust_out);
	}
	// 姿态角与角速度使用独立时间基准。跳过融合时仍要求本拍成功读取陀螺仪。
	{
		const euler_q_t *att = AttitudeEstimate_GetState(&s_fl.attitude);
		// 上一拍已有非零电机指令才允许积分，首拍仍计算比例项以启动电机。
		u16 pwm[4];
		FlightSafety_GetPwm(&s_fl.safety, pwm);
		u8 integrate = (u8)(s_pwm_output_started && s_fl.safety.pwm_ready
							&& (pwm[0] || pwm[1] || pwm[2] || pwm[3]));
		if (refresh || (phase & 1u)) {
			s32 angles[3];
#ifdef FLIGHT_STARTUP_TEST
			s_test_outer = 1;
#endif
			if (att_ok && s_att_thrust_out.valid)
				Euler_GetEulerDeg100(att, &angles[0], &angles[1], &angles[2]);
			McAttControl_Update(angles, att_ok, &s_att_thrust_out, &s_mc_att_out);
		}
		McRateControl_Update(&s_mc_rate, s_flight_mode,
							 (u8)s_fl.safety.armed, integrate,
							 s_mc_att_out.omega_d_q10,
							 s_mc_att_out.valid, s_fl.rate,
							 att_dt_ticks, att_ok, &s_mc_rate_out);
	}

	// 总推力和三轴力矩必须同拍有效；任一失效时传入无效标志，四路清零。
	ControlAllocator_Update(s_att_thrust_out.T_d_q16,
							s_mc_rate_out.tau_q20,
							(u8)(s_att_thrust_out.valid
								 && s_mc_rate_out.valid),
							&s_alloc_out);

	// 四路目标推力 → PWM，再由 FlightSafety 统一决定是否写入硬件。
	flight_output();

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

		// 姿态组帧排在估计之后，只在距下一控制拍至少还剩 500 微秒时发送，
		// 避免串口格式化侵占下一拍 5 ms 预算；不足时本拍跳过。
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
	memset(&s_schedule, 0, sizeof(s_schedule));
	ManualSetpoint_Init(&s_manual_sp);
	memset(&s_manual_sp_out, 0, sizeof(s_manual_sp_out));
	AltitudeMcPosControl_Init(&s_altitude_control);
	memset(&s_altitude_out, 0, sizeof(s_altitude_out));
	memset(&s_att_thrust_out, 0, sizeof(s_att_thrust_out));
	memset(&s_mc_att_out, 0, sizeof(s_mc_att_out));
	McRateControl_Init(&s_mc_rate);
	memset(&s_mc_rate_out, 0, sizeof(s_mc_rate_out));
	memset(&s_alloc_out, 0, sizeof(s_alloc_out));
	s_pwm_output_started = 0;
	s_alt_hold_valid = 0;
	s_alt_hold_acc_q16 = 0;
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
unsigned char FlightLoop_TestOuter(void) { return s_test_outer; }
unsigned char FlightLoop_TestTarget(void) { return s_test_target; }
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
