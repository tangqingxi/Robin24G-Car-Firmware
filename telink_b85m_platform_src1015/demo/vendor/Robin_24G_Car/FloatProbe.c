#include "FloatProbe.h"
#include <math.h>
#include "lib/include/stimer.h"

float __divsf3(float a, float b);
float __divsf3_current(float a, float b);

volatile FloatProbeResult g_float_probe;
static u32 s_last_tick;
static u8 s_have_tick;

// 已知测试输入和预期值都用 volatile，防止编译器提前算掉。
static volatile float s_fixed_a = 1.5f;
static volatile float s_fixed_b = 2.25f;
static volatile float s_fixed_c = -1.75f;
static volatile float s_fixed_d = 9.0f;
static volatile s32 s_fixed_int = -123;
static volatile unsigned long long s_mul64_a = 0x123456789ABCDEF0ULL;
static volatile unsigned long long s_mul64_b = 0x10ULL;
static volatile u32 s_mul64_hi = 0x23456789u;
static volatile u32 s_mul64_lo = 0xABCDEF00u;
static volatile float s_fixed_exp[8] = {
	3.75f,       // add
	-0.75f,      // sub
	3.375f,      // mul
	0.6666667f,  // div
	1.0f,        // cmp_lt
	0.0f,        // cmp_eq
	3.0f,        // sqrt
	-123.0f      // int -> float
};
static volatile s32 s_fixed_int_exp = -1;
static volatile float s_bench_a = 1.5f;
static volatile float s_bench_b = 2.25f;
static volatile s32 s_bench_i = -123;
static volatile float s_bench_sink;

typedef union {
	unsigned long long u;
	struct {
		u32 lo;
		u32 hi;
	} w;
} mul64_bits;

static void bench_add(volatile u32 *count, volatile u32 *sum, volatile u32 *max, u32 value)
{
	(*count)++;
	*sum += value;
	if (value > *max) {
		*max = value;
	}
}

// 固定输入分别测 softfloat 乘、除和整数互转；平均值为 sum / count。
static void bench_softfloat(void)
{
	u32 i;

	for (i = 0; i < 16; i++) {
		u32 t0 = clock_time();
		volatile float r = s_bench_a * s_bench_b;
		u32 dt = clock_time() - t0;

		s_bench_sink += r;
		bench_add(&g_float_probe.bench_mul_count,
				  &g_float_probe.bench_mul_sum_ticks,
				  &g_float_probe.bench_mul_max_ticks, dt);
	}
	for (i = 0; i < 16; i++) {
		u32 t0 = clock_time();
		volatile float r = s_bench_a / s_bench_b;
		u32 dt = clock_time() - t0;

		s_bench_sink += r;
		bench_add(&g_float_probe.bench_div_count,
				  &g_float_probe.bench_div_sum_ticks,
				  &g_float_probe.bench_div_max_ticks, dt);
	}
	for (i = 0; i < 16; i++) {
		u32 t0 = clock_time();
		volatile float r = __divsf3_current(s_bench_a, s_bench_b);
		u32 dt = clock_time() - t0;

		s_bench_sink += r;
		bench_add(&g_float_probe.div_current_count,
				  &g_float_probe.div_current_sum_ticks,
				  &g_float_probe.div_current_max_ticks, dt);
	}
	for (i = 0; i < 16; i++) {
		u32 t0 = clock_time();
		volatile float r = __divsf3(s_bench_a, s_bench_b);
		u32 dt = clock_time() - t0;

		s_bench_sink += r;
		bench_add(&g_float_probe.div_recip_count,
				  &g_float_probe.div_recip_sum_ticks,
				  &g_float_probe.div_recip_max_ticks, dt);
	}
	for (i = 0; i < 16; i++) {
		u32 t0 = clock_time();
		volatile float r = (float)s_bench_i;
		u32 dt = clock_time() - t0;

		s_bench_sink += r;
		bench_add(&g_float_probe.bench_i2f_count,
				  &g_float_probe.bench_i2f_sum_ticks,
				  &g_float_probe.bench_i2f_max_ticks, dt);
	}
	for (i = 0; i < 16; i++) {
		u32 t0 = clock_time();
		volatile s32 r = (s32)s_bench_a;
		u32 dt = clock_time() - t0;

		s_bench_sink += (float)r;
		bench_add(&g_float_probe.bench_f2i_count,
				  &g_float_probe.bench_f2i_sum_ticks,
				  &g_float_probe.bench_f2i_max_ticks, dt);
	}
}

static u32 float_bits(float v)
{
	union {
		float f;
		u32 u;
	} x;

	x.f = v;
	return x.u;
}

static void fixed_test(void)
{
	volatile float a = s_fixed_a;
	volatile float b = s_fixed_b;
	volatile float c = s_fixed_c;
	volatile float d = s_fixed_d;
	volatile s32 iv = s_fixed_int;
	volatile unsigned long long ma = s_mul64_a;
	volatile unsigned long long mb = s_mul64_b;
	mul64_bits prod;
	float actual[8];
	u32 mask = 0;
	u32 n;

	actual[0] = a + b;
	actual[1] = a - b;
	{
		u32 t0 = clock_time();

		actual[2] = a * b;
		g_float_probe.fixed_mul_ticks = clock_time() - t0;
		t0 = clock_time();
		actual[3] = a / b;
		g_float_probe.fixed_div_ticks = clock_time() - t0;
	}
	actual[4] = (a < b) ? 1.0f : 0.0f;
	actual[5] = (a == b) ? 1.0f : 0.0f;
	actual[6] = sqrtf(d);
	actual[7] = (float)iv;

	for (n = 0; n < 8; n++) {
		g_float_probe.fixed_expected[n] = s_fixed_exp[n];
		g_float_probe.fixed_actual[n] = actual[n];
		if (float_bits(actual[n]) == float_bits(s_fixed_exp[n])) {
			mask |= (u32)1u << n;
		}
	}
	g_float_probe.fixed_int_expected = s_fixed_int_exp;
	g_float_probe.fixed_int_actual = (s32)c;
	if (g_float_probe.fixed_int_actual == s_fixed_int_exp) {
		mask |= (u32)1u << 8;
	}
	g_float_probe.fixed_mask = mask;
	g_float_probe.fixed_pass = (mask == 0x1FFu) ? 1u : 0u;

	// 64 位乘法向量：高 32 位必须非零，用来核对 GCC __muldi3 ABI。
	prod.u = ma * mb;
	g_float_probe.mul64_hi_actual = prod.w.hi;
	g_float_probe.mul64_lo_actual = prod.w.lo;
	g_float_probe.mul64_hi_expected = s_mul64_hi;
	g_float_probe.mul64_lo_expected = s_mul64_lo;
	g_float_probe.mul64_pass = (prod.w.hi == s_mul64_hi
								&& prod.w.lo == s_mul64_lo) ? 1u : 0u;
}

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
	g_float_probe.probe_count = 0;
	g_float_probe.probe_sum_ticks = 0;
	g_float_probe.probe_max_ticks = 0;
	g_float_probe.ctrl_max_ticks = 0;
	g_float_probe.remain_min_ticks = 0xFFFFFFFFu;
	g_float_probe.missed_ticks = 0;
	g_float_probe.ctrl_start = 0;
	g_float_probe.fixed_mask = 0;
	g_float_probe.fixed_pass = 0;
	g_float_probe.mul64_hi_actual = 0;
	g_float_probe.mul64_lo_actual = 0;
	g_float_probe.mul64_hi_expected = 0;
	g_float_probe.mul64_lo_expected = 0;
	g_float_probe.mul64_pass = 0;
	s_last_tick = 0;
	s_have_tick = 0;

	// 固定向量只在 200 Hz 调度启动前执行一次，不进入每次探针耗时。
	fixed_test();
	bench_softfloat();
}

void FloatProbe_Run(const int in[4], u32 tick, s32 acc_mg, s32 gyro_q10)
{
	volatile float a = (float)in[0];
	volatile float b = (float)in[1];
	volatile float c = (float)in[2];
	volatile float d = (float)in[3];
	volatile float den = (float)(in[1] + 1);
	u32 dt = s_have_tick ? (u32)(tick - s_last_tick) : 0u;
	u32 t0 = clock_time();
	u32 elapsed;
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

	elapsed = (u32)(clock_time() - t0);
	g_float_probe.probe_count++;
	g_float_probe.probe_sum_ticks += elapsed;
	if (elapsed > g_float_probe.probe_max_ticks) {
		g_float_probe.probe_max_ticks = elapsed;
	}
	g_float_probe.seq++;
	s_last_tick = tick;
	s_have_tick = 1;
}

void FloatProbe_CtrlBegin(u32 now, u32 planned, u16 missed_ticks)
{
	u32 late = (u32)(now - planned);

	g_float_probe.ctrl_start = now;
	if (g_float_probe.ctrl_count == 0) {
		g_float_probe.missed_start = missed_ticks;
	}
	g_float_probe.ctrl_count++;
	g_float_probe.ctrl_late_sum_ticks += late;
	if (late > g_float_probe.ctrl_late_max_ticks) {
		g_float_probe.ctrl_late_max_ticks = late;
	}
}

void FloatProbe_CtrlEnd(u32 next_tick, u16 missed_ticks)
{
	u32 d = (u32)(clock_time() - g_float_probe.ctrl_start);
	s32 remain = (s32)(next_tick - clock_time());

	if (d > g_float_probe.ctrl_max_ticks) {
		g_float_probe.ctrl_max_ticks = d;
	}
	if (remain < 0) {
		remain = 0;
	}
	if ((u32)remain < g_float_probe.remain_min_ticks) {
		g_float_probe.remain_min_ticks = (u32)remain;
	}
	g_float_probe.missed_ticks = missed_ticks;
	g_float_probe.new_missed_ticks = (u32)missed_ticks
									  - g_float_probe.missed_start;
}
