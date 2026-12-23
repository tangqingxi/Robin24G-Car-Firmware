#pragma once
// 两字无符号数除以正的有符号分母，保留完整商和余数。
// 分母最大为 2147483647，余数左移一位不会溢出。
static void fast_div_words(u32 lo, u32 hi, u32 den, u32 *ql, u32 *qh, u32 *r)
{
    u32 top = hi < den ? 0 : hi / den;
    u32 rem = hi - top * den;
    u32 q = 0;
    if (!rem) {
        q = lo < den ? 0 : lo / den;
        rem = lo - q * den;
    } else {
        // 每轮移入一位被除数，同时写入一位商。
        int n = 32;
        do {
            rem = (rem << 1) | (lo >> 31);
            lo <<= 1;
            q <<= 1;
            if (rem >= den) { rem -= den; q++; }
        } while (--n);
    }
    *ql = q;
    *qh = top;
    *r = rem;
}
