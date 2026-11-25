#include "FloatProbe.h"
#include <math.h>

volatile FloatProbeResult g_float_probe;
static u32 s_last_tick;
static u8 s_have_tick;

void FloatProbe_Init(void)
{
	g_float_probe.magic = 0x464C4F54u; // "FLOT"
	g_float_probe.seq = 0;
	g_float_probe.add = 0.0f;
	g_float_probe.sub = 0.0f;
	g_float_probe.mul = 0.0f;
	g_float_probe.div = 0.0f;
	g_float_probe.cmp_lt = 0.0f;
	g_float_probe.cmp_eq = 0.0f;
	g_float_probe.int_to_float = 0.0f;
	g_float_probe.float_to_int = 0;
	g_float_probe.sqrt_in = 0.0f;
	g_float_probe.sqrt_out = 0.0f;
	g_float_probe.acc_x_mps2 = 0.0f;
	g_float_probe.gyro_x_rad_s = 0.0f;
	g_float_probe.dt_s = 0.0f;
	s_last_tick = 0;
	s_have_tick = 0;
}

// 所有操作数来自运行时输入，volatile 阻止常量折叠。
void FloatProbe_Run(const int in[4], u32 tick, s32 acc_mg, s32 gyro_q10)
{
	volatile float a = (float)in[0];
	volatile float b = (float)in[1];
	volatile float c = (float)in[2];
	volatile float d = (float)in[3];
	volatile float den = (float)(in[1] + 1);
	u32 dt = s_have_tick ? (u32)(tick - s_last_tick) : 0u;
	float norm2;

	g_float_probe.add = a + b;
	g_float_probe.sub = a - b;
	g_float_probe.mul = a * b;
	g_float_probe.div = a / den;
	g_float_probe.cmp_lt = (a < b) ? 1.0f : 0.0f;
	g_float_probe.cmp_eq = (a == b) ? 1.0f : 0.0f;
	g_float_probe.int_to_float = (float)(in[1] + in[2]);
	g_float_probe.float_to_int = (s32)(a + c);

	// 模拟姿态归一化所需的模长和平方根。
	norm2 = a * a + b * b + c * c + d * d;
	g_float_probe.sqrt_in = norm2;
	g_float_probe.sqrt_out = sqrtf(norm2);

	g_float_probe.acc_x_mps2 = (float)acc_mg * 0.001f * 9.80665f;
	g_float_probe.gyro_x_rad_s = (float)gyro_q10 / 1024.0f;
	g_float_probe.dt_s = (float)dt / 24000000.0f;
	g_float_probe.seq++;
	s_last_tick = tick;
	s_have_tick = 1;
}
