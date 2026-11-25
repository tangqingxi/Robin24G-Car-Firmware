/* SoftFloat 单精度测试向量；主机编译同一运行库源码。 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>

float __addsf3(float, float);
float __subsf3(float, float);
float __mulsf3(float, float);
float __divsf3(float, float);
float __floatsisf(int32_t);
float __floatunsisf(uint32_t);
int32_t __fixsfsi(float);
int __ltsf2(float, float);
int __eqsf2(float, float);
int __unordsf2(float, float);
float sqrtf(float);

static uint32_t bits(float f)
{
	uint32_t u;
	memcpy(&u, &f, sizeof(u));
	return u;
}

static int check_float(const char *name, float got, uint32_t want)
{
	if (bits(got) != want) {
		printf("FAIL %s got=0x%08X want=0x%08X\n", name, bits(got), want);
		return 1;
	}
	return 0;
}

int main(void)
{
	float nan = 0.0f;
	uint32_t nan_bits = 0x7FC00000u;

	memcpy(&nan, &nan_bits, sizeof(nan));
	if (check_float("1.5+2.25", __addsf3(1.5f, 2.25f), 0x40700000u)) return 1;
	if (check_float("-1.5-2.25", __subsf3(-1.5f, 2.25f), 0xC0700000u)) return 1;
	if (check_float("2*-3.5", __mulsf3(2.0f, -3.5f), 0xC0E00000u)) return 1;
	if (check_float("-7/2", __divsf3(-7.0f, 2.0f), 0xC0600000u)) return 1;
	if (check_float("1/0", __divsf3(1.0f, 0.0f), 0x7F800000u)) return 1;
	if (check_float("sqrt9", sqrtf(9.0f), 0x40400000u)) return 1;
	if (check_float("sqrt2", sqrtf(2.0f), 0x3FB504F3u)) return 1;
	if (check_float("-123i", __floatsisf(-123), 0xC2F60000u)) return 1;
	if (check_float("4e9u", __floatunsisf(4000000000u), 0x4F6E6B28u)) return 1;
	if (__fixsfsi(-1.75f) != -1) {
		printf("FAIL float->int\n");
		return 1;
	}
	if (__ltsf2(-2.0f, 1.0f) >= 0 || __ltsf2(2.0f, 1.0f) < 0) {
		printf("FAIL lt\n");
		return 1;
	}
	if (__eqsf2(1.0f, 1.0f) != 0 || __eqsf2(nan, nan) == 0) {
		printf("FAIL eq/nan\n");
		return 1;
	}
	if (!__unordsf2(nan, 1.0f) || __unordsf2(1.0f, 2.0f)) {
		printf("FAIL unord\n");
		return 1;
	}
	printf("PASS SoftFloat f32 vectors\n");
	return 0;
}
