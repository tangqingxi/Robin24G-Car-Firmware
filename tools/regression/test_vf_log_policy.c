#include <stdio.h>
#include "VfLogPolicy.h"

int main(void)
{
	if (VfLogHasBudget(0u, 35999u)) return 1;
	if (!VfLogHasBudget(0u, 36000u)) return 1;
	if (VfLogHasBudget(0u, 35000u)) return 1;
	if (!VfLogHasBudget(0xFFFFFF00u, 0x00008BA0u)) return 1;
	printf("PASS vf log policy: 1.499 ms blocked, 1.500 ms allowed, wrap ok\n");
	return 0;
}
