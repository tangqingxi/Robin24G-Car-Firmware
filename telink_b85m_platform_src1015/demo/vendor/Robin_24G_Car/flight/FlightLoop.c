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
#include "ThrustTelemetry.h"
#if C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH
#include "YawBiasAllocBench.h"
#endif
#if C_ATT_KP_BENCH
#include "AttitudeKpBench.h"
#endif
#include "VerticalControl.h"
#include "RcInput.h"
#include "AttitudeControl.h"
#include "RateTorque.h"
#include "FlightSafety.h"
#include "MotorMixer.h"
#include "my_t3488.h"
#include "ImuMeasure.h"
#include "AttitudeEstimate.h"
#ifdef FLIGHT_STARTUP_TEST
static u8 s_replay_att_updated;
#endif
#if C_FLIGHT_BARO_EN
#include "BaroMeasure.h"
#endif

#if C_FLIGHT_BARO_EN
// 垂向控制状态与 K3 按键沿锁存。
static VerticalControl s_vertical_control;
static u8 s_vertical_key_press;
#endif

/*
 * 当前机载飞控链路（从本文件顺序可读出）：
 *   64 Hz BaroMeasure → BaroHb（零点/HB）→ BaroVerticalEstimate
 *   （200 Hz 拍更新 5 Hz 高度低通 + 130 点最小二乘垂速）
 *   → VerticalControl（中位锁高/离中杆量控垂速，K3 按键接管）
 *   → MotorMixer → FlightSafety → 四路 PWM。
 *
 * 每拍实际执行顺序：
 *   1. 遥控与采样前安全检查：更新超时，失联/指令超时先清四路 PWM；
 *   2. IMU 与姿态估计：读取六轴，更新姿态和故障标记；
 *   3. 垂向估计与控制：BaroVerticalEstimate 更新高度/垂速，
 *      VerticalControl 计算本拍油门；
 *   4. 姿态外环与角速度内环：计算横滚/俯仰/偏航修正；
 *   5. 故障判定、混控与电机输出：FlightSafety 处理急停/失联/上锁，
 *      MotorMixer 生成四路实际 PWM；
 *   6. 气压采样与 UART：BaroMeasure → BaroHb，发 B6/K6 遥测。
 */

// TC32 使用 -fpack-struct；这里逐个把跨模块指针/32 位成员对齐到 4 字节，
// 不能只给 s_fl 整体加 aligned(4)（基址对齐不能修复成员偏移）。
typedef struct __attribute__((aligned(4))) {
	RcInput rc __attribute__((aligned(4)));
	AttitudeControl attc __attribute__((aligned(4)));
	RateTorque rate_torque __attribute__((aligned(4)));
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
// 上一控制拍实际请求的总推力，Q16 N；K3 接管首拍继承它。
// 上锁、解锁首拍和锁存中的 K3 请求都必须清掉该状态。
static s32 s_prev_total_thrust_q16;
// 遥控包路径记录的上锁/解锁沿，供控制拍强制复位 K3 和推力继承。
static u8 s_disarm_pending;
static u8 s_unlock_pending;
static u8 s_armed_last;

// 编译期锁住指针接口的 4 字节地址；若以后增删成员导致偏移变化，构建直接失败。
#define FLIGHT_ALIGN4(expr) ((expr) & 3u)
typedef char flight_align_rc[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, rc)) ? -1 : 1];
typedef char flight_align_attc[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, attc)) ? -1 : 1];
typedef char flight_align_rate_torque[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, rate_torque)) ? -1 : 1];
typedef char flight_align_attitude[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, attitude)) ? -1 : 1];
typedef char flight_align_imu[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, imu)) ? -1 : 1];
typedef char flight_align_rate[FLIGHT_ALIGN4(__builtin_offsetof(FlightLoopState, rate)) ? -1 : 1];
typedef char flight_align_rc_cmd[FLIGHT_ALIGN4(__builtin_offsetof(RcInput, cmd)) ? -1 : 1];
typedef char flight_align_rc_pkt[FLIGHT_ALIGN4(__builtin_offsetof(RcInput, pkt_tick)) ? -1 : 1];
typedef char flight_align_event_cmd[FLIGHT_ALIGN4(__builtin_offsetof(RcInputEvent, cmd)) ? -1 : 1];
typedef char flight_align_euler_q[FLIGHT_ALIGN4(__builtin_offsetof(euler_q_t, q)) ? -1 : 1];
typedef char flight_align_euler_t[FLIGHT_ALIGN4(__builtin_offsetof(euler_q_t, t_ms)) ? -1 : 1];
typedef char flight_align_att_tgt[FLIGHT_ALIGN4(__builtin_offsetof(AttitudeControl, tgt_rate)) ? -1 : 1];
typedef char flight_align_mix_front[(__builtin_offsetof(MotorMixerOutput, front) & 1u) ? -1 : 1];

static void flight_state_reset(void)
{
	int i;

	RcInput_Init(&s_fl.rc);
	AttitudeControl_Init(&s_fl.attc);
	RateTorque_Init(&s_fl.rate_torque);
	FlightSafety_Init(&s_fl.safety);

	AttitudeEstimate_Init(&s_fl.attitude);
	s_fl.stats_init = 0;
	s_fl.max_gap_ms = 0;
	s_fl.missed_ticks = 0;
	s_fl.last_actual = 0;
	s_prev_total_thrust_q16 = 0;
	s_disarm_pending = 0;
	s_unlock_pending = 0;
	s_armed_last = 0;
	ImuMeasure_Init(&s_fl.imu);
	for (i = 0; i < 3; i++) {
		s_fl.rate[i] = 0;
	}
}

#if C_FLIGHT_BARO_EN
// 64 Hz 温补压力只用于建立零点和 HB；K3 的 200 Hz 高度/垂速由
// BaroVerticalEstimate 在控制拍里更新。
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
	FlightSafety_InitPwm(&s_fl.safety);

#if C_FLIGHT_BARO_EN
	BaroMeasure_Init(clock_time());
	BaroHb_Init();
	// K3 200 Hz 估计链：64 Hz HB 入队，200 Hz 每拍更新。
	BaroVerticalEstimate_Init();
	VerticalControl_Init(&s_vertical_control);
	s_vertical_key_press = 0;
	BaroTelemetry_Init(clock_time());
#endif
	now = clock_time();
	AttitudeTelemetry_Init(now);
#if C_FLIGHT_THRUST_TELEM
	ThrustTelemetry_Init(now);
#endif
#if C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH
	YawBiasAllocBench_Init(now);
#endif
#if C_ATT_KP_BENCH
	AttitudeKpBench_Init(now);
#endif
	s_fl.next_tick = now + FLIGHT_PERIOD_TICKS;
	s_fl.inited = 1;
}

// 收包路径：先消费 0001/0002，再更新同包目标；0001 在本包立即清四路。
void FlightLoop_OnRcPacket(unsigned short thr, unsigned short rot,
						   unsigned short fb, unsigned short lr,
						   unsigned short key)
{
	RcInputEvent ev;
	u32 now = clock_time();
	u8 thr_low, center, stop;
	u8 was_armed;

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
	was_armed = s_fl.safety.armed;
	stop = FlightSafety_OnKey(&s_fl.safety, ev.key, ev.packet_valid,
							  thr_low, center, AttitudeEstimate_IsReady(&s_fl.attitude),
							  s_fl.rc.link);
	if (stop) {
		// 急停优先：先锁存并写四路 0 PWM，不再做同包目标换算。
		FlightSafety_Lock(&s_fl.safety, stop);
		s_disarm_pending = 1;
		s_unlock_pending = 0;
		return;
	}
	// 同一控制拍内可能先上锁再解锁；记录两个沿，让控制拍强制复位 K3。
	if (was_armed && !s_fl.safety.armed) {
		s_disarm_pending = 1;
		s_unlock_pending = 0;
	} else if (!was_armed && s_fl.safety.armed) {
		s_unlock_pending = 1;
	}
#if C_FLIGHT_BARO_EN
	if (FlightSafety_TakeDemoKey(&s_fl.safety)) {
		// 每个短按沿只置一次，长按或重复遥控包不会再次触发。
		s_vertical_key_press = 1;
	}
#endif
	if (ev.packet_valid) {
		AttitudeControl_OnStick(&s_fl.attc, ev.cmd);
	}
}

// 采样前安全门：失联/指令超时先把四路写 0，之后才允许读 IMU。
void FlightLoop_PreSampleSafety(void)
{
	if (!s_fl.rc.link) {
		AttitudeControl_Inhibit(&s_fl.attc);
		RateTorque_ClearOutputs(&s_fl.rate_torque);
		FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_LINK);
	} else if (!s_fl.rc.cmd_ok) {
		AttitudeControl_Inhibit(&s_fl.attc);
		RateTorque_ClearOutputs(&s_fl.rate_torque);
		FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_CMD);
	}
}

void FlightLoop_Process(void)
{
	// 固定顺序：遥控/安全门 → IMU/姿态 → 垂向估计/控制
	// → 姿态外环/角速度内环 → 故障/混控/输出 → 气压/UART。
	u32 now, planned;
	u8 att_updated = 0;
#ifdef FLIGHT_STARTUP_TEST
	s_replay_att_updated = 0;
#endif
	u8 ctrl_ok = 0;
	s32 thr_cmd;
	s32 total_thrust_q16;
	s32 k3_prev_total_q16 = 0;
	s32 k3_first_total_q16 = 0;
	u8 k3_event = 0;
	u8 just_armed = 0;
	u8 armed_now;
	u8 was_armed_tick;
	u32 att_dt_ticks = 0;
	u8 thrust_limited = 0;
	int i;
#if C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH
	s16 bench_gyro_raw_z = 0;
	u8 bench_imu_valid = 0;
#endif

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
#if C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH
	YawBiasAllocBench_TickStart(now, s_fl.next_tick);
#endif
#if C_ATT_KP_BENCH
	AttitudeKpBench_TickStart(now);
#endif
#if C_FLIGHT_THRUST_TELEM
	ThrustTelemetry_TickStart(now);
#endif

	RcInput_UpdateTimeouts(&s_fl.rc, now);
	// 必须在下面的 t3488_read_6axis/Euler 之前完成四路清零。
	FlightLoop_PreSampleSafety();

	armed_now = s_fl.safety.armed;
	was_armed_tick = s_armed_last;
#if C_FLIGHT_BARO_EN
	// 上锁沿（含 PreSampleSafety 的失联/超时锁）强制清空 K3 状态，
	// 防止同一控制拍内“上锁后又解锁”残留接管。
	if (!armed_now && was_armed_tick) {
		s_disarm_pending = 1;
	}
	if (s_disarm_pending) {
		VerticalControl_Init(&s_vertical_control);
		s_vertical_key_press = 0;
		s_prev_total_thrust_q16 = 0;
		s_disarm_pending = 0;
	}
#endif
	// 解锁首拍（含同一拍内先上锁再解锁）不算正常接管拍。
	just_armed = (u8)(s_unlock_pending
					  || (armed_now && !was_armed_tick));
	s_unlock_pending = 0;
	s_armed_last = armed_now;
	if (!armed_now || just_armed) {
		// 上锁期间不允许任何请求总推力跨拍继承。
		s_prev_total_thrust_q16 = 0;
#if C_FLIGHT_BARO_EN
		// 丢弃解锁前锁存的 K3 短按沿，解锁首拍也不允许 K3 接管。
		s_vertical_key_press = 0;
#endif
	}

	{
		ImuSample imu;
		u8 read_fail = ImuMeasure_Update(&s_fl.imu, &imu);

		if (read_fail) {
			AttitudeControl_ClearOutputs(&s_fl.attc);
			RateTorque_ClearOutputs(&s_fl.rate_torque);
			FlightSafety_Lock(&s_fl.safety, FLIGHT_LOCK_ATT);
#if C_ATT_KP_BENCH
			AttitudeKpBench_MarkInvalid();
#endif
		} else {
			for (i = 0; i < 3; i++) {
				s_fl.rate[i] = imu.gyro_q10[i];
			}
			att_dt_ticks = imu.dt_ticks;
#if C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH
			bench_gyro_raw_z = imu.raw_gyro[2];
			bench_imu_valid = 1;
#endif
#if C_ATT_KP_BENCH
			AttitudeKpBench_BeforeEstimate(&s_fl.attitude, now);
			// 台架第 0 组 Kp=2.0；不改变正式基线的 0.5 默认路径。
			att_updated = AttitudeEstimate_UpdateKp(
				&s_fl.attitude, imu.acc_mg, imu.gyro_q10, imu.tick,
				imu.dt_ticks, FLIGHT_ATT_KP_BENCH_0_Q15);
			AttitudeKpBench_AfterEstimate(&s_fl.attitude, &imu,
										  att_updated);
#else
			att_updated = AttitudeEstimate_Update(&s_fl.attitude,
				imu.acc_mg, imu.gyro_q10, imu.tick, imu.dt_ticks);
#endif
			if (att_updated) {
				FlightSafety_NoteAttitude(&s_fl.safety);
			}
		}
	}
#ifdef FLIGHT_STARTUP_TEST
	s_replay_att_updated = att_updated;
#endif
#if C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH
	YawBiasAllocBench_Service(now, s_fl.safety.armed);
#endif

	thr_cmd = s_fl.rc.cmd[0];
#if C_FLIGHT_BARO_EN
	{
		s32 vertical_h_q16;
		s32 vertical_vz_q16;
		u32 vertical_sample_tick;
		u8 vertical_ready;
		u8 k3_key;
		s32 vertical_throttle;

		// 每拍用最近 HB 更新 5 Hz 高度低通和 130 点拟合，再让垂向控制
		// 读取同拍结果。只有拟合窗口填满且压力未过期，垂向控制才能接管。
		BaroVerticalEstimate_Step(now);
		vertical_ready = BaroVerticalEstimate_GetControl(
			now, &vertical_h_q16, &vertical_vz_q16, &vertical_sample_tick);
		(void)vertical_sample_tick;
		k3_key = (armed_now && !just_armed) ? s_vertical_key_press : 0;
		vertical_throttle = VerticalControl_Update(
			&s_vertical_control, k3_key,
			s_fl.safety.armed,
			(s_fl.rc.link && s_fl.rc.cmd_ok) ? 1u : 0u,
			AttitudeEstimate_IsReady(&s_fl.attitude),
			vertical_ready, vertical_h_q16, vertical_vz_q16,
			s_fl.rc.cmd[0], s_prev_total_thrust_q16);
		s_vertical_key_press = 0;
		// 垂向控制输出进入实际混控，之后仍由 FlightSafety 处理。
		thr_cmd = vertical_throttle;
		// 取走本拍模式事件；接管首拍直接继承上一拍请求总推力，
		// 当前油门只参与垂向目标，不再改变首拍推力。
		k3_event = VerticalControl_TakeEvent(&s_vertical_control);
	}
#endif

	// 手动/ K3 的虚拟油门统一换算成总推力；零推力时外环暂停偏航积分。
	total_thrust_q16 = MotorMixer_ManualThrustQ16(thr_cmd);
	if (k3_event == VERTICAL_EVENT_ENTRY) {
		total_thrust_q16 = s_prev_total_thrust_q16;
	}
	if (k3_event != VERTICAL_EVENT_NONE) {
		k3_prev_total_q16 = s_prev_total_thrust_q16;
		k3_first_total_q16 = total_thrust_q16;
	}
	// 解锁首拍四路必须为 0：−250 低杆边界和最低杆解锁后同拍收到
	// 中杆包都不能在首拍产生推力。
	if (just_armed) {
		total_thrust_q16 = 0;
	}
	// 只在上锁状态之外保存请求总推力；上锁期间保持清零。
	s_prev_total_thrust_q16 = s_fl.safety.armed ? total_thrust_q16 : 0;
	if (att_updated && s_fl.rc.link && s_fl.rc.cmd_ok) {
		AttitudeControl_Update(&s_fl.attc,
							   AttitudeEstimate_GetState(&s_fl.attitude),
							   s_fl.safety.armed, total_thrust_q16,
							   att_dt_ticks);
		// 同一拍、同一组角速度样本：姿态外环 → 角速度误差 → α → τ。
		RateTorque_Update(&s_fl.rate_torque, s_fl.attc.tgt_rate, s_fl.rate);
		ctrl_ok = 1;
	} else {
		AttitudeControl_ClearOutputs(&s_fl.attc);
		RateTorque_ClearOutputs(&s_fl.rate_torque);
	}

	FlightSafety_UpdateFaults(&s_fl.safety, s_fl.rc.link, s_fl.rc.cmd_ok,
							  att_updated, ctrl_ok);
	if (!s_fl.safety.armed) {
		// 姿态更新失败等故障在垂向计算之后才上锁：除记录上锁沿外，
		// 本拍就复位 K3，不能把激活状态留到下一拍。
		if (s_armed_last) {
			s_disarm_pending = 1;
		}
		s_armed_last = 0;
		s_prev_total_thrust_q16 = 0;
#if C_FLIGHT_BARO_EN
		if (s_vertical_control.mode != VERTICAL_OFF) {
			VerticalControl_Init(&s_vertical_control);
			s_disarm_pending = 0;
		}
		s_vertical_key_press = 0;
#endif
	} else {
		s_armed_last = 1;
	}
#if C_ALLOC_PERF_BENCH
	int base_pwm = MotorMixer_Thrust(thr_cmd);
#endif
	{
		MotorMixerOutput mix;

#if C_YAW_BIAS_BENCH
		{
			u16 bench_pwm[4];

			// 偏航零偏构建：四路等 PWM 直接过安全门，不经过分配器。
			YawBiasAllocBench_GetPwm(bench_pwm);
			mix.front = bench_pwm[0];
			mix.rear = bench_pwm[1];
			mix.left = bench_pwm[2];
			mix.right = bench_pwm[3];
			mix.limited = 0;
			for (i = 0; i < 4; i++) {
				mix.thrust_q16[i] = 0;
			}
			FlightSafety_Apply(&s_fl.safety, &mix);
		}
#elif C_ATT_KP_BENCH
#if C_ATT_KP_MOTOR_ON
		{
			// 带桨台架：只用原始手动油门映射四路等 PWM；
			// 姿态杆、姿态估计和 K3 都不参与电机输出。
			int bench_pwm = MotorMixer_Thrust(s_fl.rc.cmd[0]);

			mix.front = (u16)bench_pwm;
			mix.rear = (u16)bench_pwm;
			mix.left = (u16)bench_pwm;
			mix.right = (u16)bench_pwm;
			mix.limited = 0;
			for (i = 0; i < 4; i++) {
				mix.thrust_q16[i] = 0;
			}
			FlightSafety_Apply(&s_fl.safety, &mix);
		}
#else
		// 姿态 Kp 对比构建：电机保持停转，四路零输出仍过安全门锁存。
		mix.front = 0;
		mix.rear = 0;
		mix.left = 0;
		mix.right = 0;
		mix.limited = 0;
		for (i = 0; i < 4; i++) {
			mix.thrust_q16[i] = 0;
		}
		FlightSafety_Apply(&s_fl.safety, &mix);
#endif
#elif C_ALLOC_PERF_BENCH
		YawBiasAllocBench_AllocStart(clock_time());
		MotorMixer_Allocate(base_pwm, s_fl.rate_torque.tau_cmd, &mix);
		YawBiasAllocBench_AllocEnd(clock_time(), &mix);
		FlightSafety_Apply(&s_fl.safety, &mix);
#else
		MotorMixer_AllocateThrust(total_thrust_q16,
								  s_fl.rate_torque.tau_cmd, &mix);
		FlightSafety_Apply(&s_fl.safety, &mix);
#endif
		thrust_limited = mix.limited;
	}

#if C_FLIGHT_BARO_EN
	flight_baro_step();
	{
		u16 pwm[4];

		// 先发 B6，再发 K6；串口忙时各自保留待发帧，下一拍继续。
		FlightSafety_GetPwm(&s_fl.safety, pwm);
		BaroTelemetry_Service(clock_time(), pwm);
		VerticalControl_Service(&s_vertical_control, clock_time(), pwm);
	}
#endif
#if !C_ATT_KP_BENCH
	{
		const euler_q_t *att = NULL;

		// 姿态组帧排在控制和原有遥测之后，给下一拍留出 500 微秒。
		if (att_updated && (s32)(s_fl.next_tick - clock_time())
				>= (s32)(500u * FLIGHT_TICKS_PER_US)) {
			att = AttitudeEstimate_GetState(&s_fl.attitude);
		}
		AttitudeTelemetry_Service(now, att);
	}
#endif
#if C_FLIGHT_THRUST_TELEM
	{
		u16 actual_pwm[4];
		u8 vmode = 0;

		FlightSafety_GetPwm(&s_fl.safety, actual_pwm);
#if C_FLIGHT_BARO_EN
		vmode = s_vertical_control.mode;
#endif
		ThrustTelemetry_Service(clock_time(), vmode, s_fl.safety.armed,
								s_fl.rc.cmd, total_thrust_q16,
								&s_fl.attc, s_fl.rate_torque.tau_cmd,
								s_fl.rate, actual_pwm, thrust_limited,
								s_fl.missed_ticks, k3_event,
								k3_prev_total_q16, k3_first_total_q16);
		ThrustTelemetry_TickEnd(clock_time());
	}
#endif
#if C_ATT_KP_BENCH
#if C_ATT_KP_MOTOR_ON
	{
		u16 actual_pwm[4];

		// 安全门之后的四路实际输出；未解锁时 FlightSafety 已写 0。
		FlightSafety_GetPwm(&s_fl.safety, actual_pwm);
		AttitudeKpBench_SetPwm(actual_pwm, s_fl.safety.armed);
	}
#endif
	AttitudeKpBench_Service(clock_time(), &s_fl.attitude, s_fl.missed_ticks);
	AttitudeKpBench_TickEnd(clock_time());
#endif
#if C_YAW_BIAS_BENCH || C_ALLOC_PERF_BENCH
	{
		u16 actual_pwm[4];

		// 整拍结束：读取实际 PWM，连同 yaw 目标、Z 轴陀螺和调度统计送给诊断模块。
		FlightSafety_GetPwm(&s_fl.safety, actual_pwm);
#if C_YAW_BIAS_BENCH
		YawBiasAllocBench_TickEnd(clock_time(), actual_pwm, 0,
								  s_fl.attc.tgt_rate[2],
								  bench_gyro_raw_z, s_fl.rate[2],
								  bench_imu_valid, s_fl.safety.armed,
								  s_fl.missed_ticks);
#else
		YawBiasAllocBench_TickEnd(clock_time(), actual_pwm, (u16)base_pwm,
								  s_fl.attc.tgt_rate[2],
								  bench_gyro_raw_z, s_fl.rate[2],
								  bench_imu_valid, s_fl.safety.armed,
								  s_fl.missed_ticks);
#endif
	}
#endif
}

// 供地面工具读取当前安全状态和控制调度统计；不改变控制行为。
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

// 供地面工具/主机回归读取当前拍的目标角加速度和目标力矩。
// 不改变控制行为，也不改变原有姿态遥测帧或 PWM 输出。
void FlightLoop_GetRateTorqueDiag(s32 alpha_cmd[3], s32 tau_cmd[3],
								  u8 *tau_calibrated)
{
	int i;

	if (alpha_cmd) {
		for (i = 0; i < 3; i++) {
			alpha_cmd[i] = s_fl.rate_torque.alpha_cmd[i];
		}
	}
	if (tau_cmd) {
		for (i = 0; i < 3; i++) {
			tau_cmd[i] = s_fl.rate_torque.tau_cmd[i];
		}
	}
	if (tau_calibrated) {
		*tau_calibrated = s_fl.rate_torque.tau_calibrated;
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

#if defined(FLIGHT_VERTICAL_TEST) && C_FLIGHT_BARO_EN
// 仅主机 K3 回归使用：读取正常飞控入口内的定高控制状态。
const VerticalControl *FlightLoop_VerticalTestState(void)
{
	return &s_vertical_control;
}
#endif

#ifdef FLIGHT_ORDER_TEST
// 仅主机顺序回归使用：建立最小可运行状态，不启动 IMU/PWM 采样。
void FlightLoop_OrderTestReset(void)
{
	RcInput_Init(&s_fl.rc);
	AttitudeControl_Init(&s_fl.attc);
	RateTorque_Init(&s_fl.rate_torque);
	FlightSafety_Init(&s_fl.safety);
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
