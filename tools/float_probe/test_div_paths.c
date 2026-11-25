#include <stdio.h>
#include <stdint.h>
#include <string.h>

float __divsf3(float, float);
float __divsf3_current(float, float);

static uint32_t bits(float f)
{
	uint32_t u;

	memcpy(&u, &f, sizeof(u));
	return u;
}

static float from_bits(uint32_t u)
{
	float f;

	memcpy(&f, &u, sizeof(f));
	return f;
}

static int check(const char *name, float a, float b)
{
	float cur = __divsf3_current(a, b);
	float rec = __divsf3(a, b);
	uint32_t cb = bits(cur);
	uint32_t rb = bits(rec);
	int nan = ((cb & 0x7FFFFFFFu) > 0x7F800000u
			   && (rb & 0x7FFFFFFFu) > 0x7F800000u);

	if (!nan && cb != rb) {
		printf("FAIL %s current=0x%08X reciprocal=0x%08X\n",
			   name, cb, rb);
		return 1;
	}
	printf("OK %s current=0x%08X reciprocal=0x%08X\n", name, cb, rb);
	return 0;
}

int main(void)
{
	uint32_t fail = 0;
	float inf = from_bits(0x7F800000u);
	float nan = from_bits(0x7FC00000u);
	float sub = from_bits(0x00000001u);

	fail |= check("1/3", 1.0f, 3.0f);
	fail |= check("-7/2", -7.0f, 2.0f);
	fail |= check("1/0", 1.0f, 0.0f);
	fail |= check("0/0", 0.0f, 0.0f);
	fail |= check("1/inf", 1.0f, inf);
	fail |= check("inf/1", inf, 1.0f);
	fail |= check("inf/inf", inf, inf);
	fail |= check("nan/1", nan, 1.0f);
	fail |= check("1/nan", 1.0f, nan);
	fail |= check("sub/3", sub, 3.0f);
	fail |= check("max/3", from_bits(0x7F7FFFFFu), 3.0f);
	puts(fail ? "FAIL div compare" : "PASS div compare: special values match");
	return fail ? 1 : 0;
}
