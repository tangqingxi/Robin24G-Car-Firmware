#include <stdio.h>
#include <string.h>
#include "VfLogFormat.h"

int main(void)
{
	char buf[160];
	u8 n;
	u8 hb_n;

	n = VfLog_FormatHeader(buf, sizeof(buf));
	if (!n) return 1;
	fwrite(buf, 1, n, stdout);
	hb_n = VfLog_Format(buf, sizeof(buf), "HBV", 0xFFFFFFFFu, 0xFFFFFFFFu,
						-1000, -123456, -123456, -123456, -123456,
						1, 1, -2147483647, -2147483647, -2147483647,
						0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu);
	if (!hb_n) return 2;
	fwrite(buf, 1, hb_n, stdout);
	n = VfLog_Format(buf, sizeof(buf), "VF", 123, 7, 0, 100, 200,
					 300, 400, 1, 1, 0, 0, 0, 0, 0, 0, 0);
	if (!n) return 3;
	fwrite(buf, 1, n, stdout);
	if (VfLog_Format(buf, 8, "VF", 1, 2, 3, 4, 5, 6, 7, 1, 1,
					 0, 0, 0, 0, 0, 0, 0)) return 4;
	return 0;
}
