#include <stdio.h>
#include <stdint.h>

extern unsigned long long __muldi3(unsigned long long a,
								   unsigned long long b);

int main(void)
{
	unsigned long long p;

	p = __muldi3(0x123456789ABCDEF0ULL, 0x10ULL);
	printf("p=%016llX hi=%08X lo=%08X\n", p,
		   (unsigned)(p >> 32), (unsigned)p);
	if (p != 0x23456789ABCDEF00ULL || (unsigned)(p >> 32) == 0) {
		puts("FAIL muldi3 high");
		return 1;
	}
	p = __muldi3(0xFFFFFFFFFFFFFFFFULL, 2ULL);
	if (p != 0xFFFFFFFFFFFFFFFEULL) {
		puts("FAIL muldi3 carry");
		return 1;
	}
	puts("PASS __muldi3 64-bit high/carry");
	return 0;
}
