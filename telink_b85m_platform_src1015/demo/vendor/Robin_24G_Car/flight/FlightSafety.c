#include "FlightSafety.h"
#include "UserPwm.h"

// 四路电机 PWM 输出。按机体布局：前=左前 LF/PWM1，后=左后 LB/PWM3，
// 左=右后 RB/PWM0，右=右前 RF/PWM2；参数顺序为前、后、左、右。
static void safety_write(unsigned short front, unsigned short rear,
						 unsigned short left, unsigned short right)
{
	LFmotDuty = front;
	LBmotDuty = rear;
	RBmotDuty = left;
	RFmotDuty = right;
	Update4MotPwmDuty();
}

void FlightSafety_Init(FlightSafety *s)
{
	s->armed = 0;
	s->reason = FLIGHT_LOCK_BOOT;
	s->key_prev = 0;
	s->att_ever_ready = 0;
	s->pwm_ready = 0;
	s->demo_key = 0;
}

// 正常飞控启动时初始化 PWM，并立即进入 BOOT 锁定、四路写 0。
// 只初始化一次；抓包/台架模式不调用本函数，因此 pwm_ready 保持 0。
void FlightSafety_InitPwm(FlightSafety *s)
{
	if (!s->pwm_ready) {
		User_pwm_init_func();
		s->pwm_ready = 1;
	}
	FlightSafety_Lock(s, FLIGHT_LOCK_BOOT);
}

// 上锁：清 armed，记录首次给出的原因；PWM 已初始化时立即写四路 0。
// reason=0 表示只清解锁状态、不覆盖原有锁定原因。
void FlightSafety_Lock(FlightSafety *s, unsigned char reason)
{
	s->armed = 0;
	if (reason) {
		s->reason = reason;
	}
	if (s->pwm_ready) {
		safety_write(0, 0, 0, 0);
	}
}

// 记录姿态曾至少成功更新过一次；之后若更新中断，锁定原因记为姿态故障，
// 而不是上电未就绪。
void FlightSafety_NoteAttitude(FlightSafety *s)
{
	s->att_ever_ready = 1;
}

/*
 * 每个 RF 包调用一次，按键按位解析，只在 0→1 上升沿动作。
 *   0001 急停：立即要求锁定，同包即使出现 0002 也不解锁。
 *   0002 解锁：仅当本包有效、油门低位、三轴回中、姿态就绪、链路有效时解锁；
 *              条件不满足也消费这次按键沿，后续重复包不能补解锁。
 *   0004 K3：只记录一次待取走的事件，不改变解锁状态。
 * 返回非 0 表示调用方必须立即执行 FlightSafety_Lock()。
 */
unsigned char FlightSafety_OnKey(FlightSafety *s, unsigned short key,
								 unsigned char packet_valid,
								 unsigned char thr_low,
								 unsigned char sticks_center,
								 unsigned char att_ready,
								 unsigned char link_ok)
{
	unsigned char new_estop = (key & FLIGHT_EVENT_ESTOP)
							  && !(s->key_prev & FLIGHT_EVENT_ESTOP);
	unsigned char new_unlock = (key & FLIGHT_EVENT_UNLOCK)
							   && !(s->key_prev & FLIGHT_EVENT_UNLOCK);
	unsigned char new_demo = (key & FLIGHT_EVENT_DEMO)
							 && !(s->key_prev & FLIGHT_EVENT_DEMO);
	s->key_prev = key;

	// 急停优先：先清 K3 事件并上锁，同包同时出现解锁位也不再处理解锁。
	if (new_estop) {
		s->demo_key = 0;
		s->armed = 0;
		s->reason = FLIGHT_LOCK_MANUAL;
		return FLIGHT_LOCK_MANUAL;
	}

	if (new_demo) {
		// 只记录按键沿。K3 模式切换不要求已解锁，也不依赖姿态或气压，
		// 因此这里不检查其它条件。
		s->demo_key = 1;
	}
	if (new_unlock) {
		if (packet_valid && !(key & FLIGHT_EVENT_ESTOP)
			&& thr_low && sticks_center && att_ready && link_ok
			) {
			s->armed = 1;
			s->reason = FLIGHT_LOCK_NONE;
		}
		// 条件不满足：本次 0002 沿已消费，保持上锁，不排队等待以后补解锁。
	}
	return 0;
}

// 失联、指令超时或姿态未更新统一上锁。检查顺序即锁定原因优先级：
// 链路失联 > 指令超时 > 姿态故障。姿态从未就绪时原因记为上电锁定。
void FlightSafety_UpdateFaults(FlightSafety *s, unsigned char link_ok,
							   unsigned char cmd_ok, unsigned char att_updated)
{
	if (!link_ok) {
		FlightSafety_Lock(s, FLIGHT_LOCK_LINK);
	} else if (!cmd_ok) {
		FlightSafety_Lock(s, FLIGHT_LOCK_CMD);
	} else if (!att_updated) {
		FlightSafety_Lock(s, s->att_ever_ready
						  ? FLIGHT_LOCK_ATT : FLIGHT_LOCK_BOOT);
	}
}

// 正式 PWM 出口：PWM 未初始化时直接返回；上锁时强制四路 0；
// 已解锁才把混控结果写到四路。
void FlightSafety_Apply(FlightSafety *s, const MotorMixerOutput *out)
{
	if (!s->pwm_ready) {
		return;
	}
	if (!s->armed) {
		safety_write(0, 0, 0, 0);
		return;
	}
	safety_write(out->front, out->rear, out->left, out->right);
}

// 取走一次 K3 短按事件：读取后立即清零，保证同一次按键沿只被消费一次。
unsigned char FlightSafety_TakeDemoKey(FlightSafety *s)
{
	unsigned char v = s->demo_key;

	s->demo_key = 0;
	return v;
}

// 读取当前四路实际 PWM，顺序为前、后、左、右；只读，不影响安全状态。
void FlightSafety_GetPwm(const FlightSafety *s, unsigned short out[4])
{
	(void)s;
	out[0] = LFmotDuty;
	out[1] = LBmotDuty;
	out[2] = RBmotDuty;
	out[3] = RFmotDuty;
}
