/* GCC TC32 软浮点入口；运算主体来自 Berkeley SoftFloat 3e。 */
#include <stdint.h>
#include "softfloat.h"

static float32_t from_float(float a)
{
	union {
		float f;
		uint32_t u;
	} x;
	float32_t r;

	x.f = a;
	r.v = x.u;
	return r;
}

static float to_float(float32_t a)
{
	union {
		float f;
		uint32_t u;
	} x;

	x.u = a.v;
	return x.f;
}

float __addsf3(float a, float b)
{
	return to_float(f32_add(from_float(a), from_float(b)));
}

float __subsf3(float a, float b)
{
	return to_float(f32_sub(from_float(a), from_float(b)));
}

float __mulsf3(float a, float b)
{
	return to_float(f32_mul(from_float(a), from_float(b)));
}

float32_t f32_div_recip(float32_t a, float32_t b);

float __divsf3(float a, float b)
{
	// 诊断镜像默认使用倒数近似加修正路径。
	return to_float(f32_div_recip(from_float(a), from_float(b)));
}

float __divsf3_current(float a, float b)
{
	return to_float(f32_div(from_float(a), from_float(b)));
}

float __floatsisf(int32_t a)
{
	return to_float(i32_to_f32(a));
}

float __floatunsisf(uint32_t a)
{
	return to_float(ui32_to_f32(a));
}

int32_t __fixsfsi(float a)
{
	return f32_to_i32(from_float(a), softfloat_round_minMag, false);
}

int __ltsf2(float a, float b)
{
	return f32_lt(from_float(a), from_float(b)) ? -1 : 1;
}

int __lesf2(float a, float b)
{
	return f32_le(from_float(a), from_float(b)) ? -1 : 1;
}

int __gtsf2(float a, float b)
{
	return f32_lt(from_float(b), from_float(a)) ? 1 : -1;
}

int __gesf2(float a, float b)
{
	return f32_le(from_float(b), from_float(a)) ? 1 : -1;
}

int __eqsf2(float a, float b)
{
	return f32_eq(from_float(a), from_float(b)) ? 0 : 1;
}

int __nesf2(float a, float b)
{
	return f32_eq(from_float(a), from_float(b)) ? 0 : 1;
}

int __unordsf2(float a, float b)
{
	union {
		float f;
		uint32_t u;
	} x, y;

	x.f = a;
	y.f = b;
	return ((x.u & 0x7FFFFFFFu) > 0x7F800000u
			|| (y.u & 0x7FFFFFFFu) > 0x7F800000u) ? 1 : 0;
}

float sqrtf(float a)
{
	return to_float(f32_sqrt(from_float(a)));
}
