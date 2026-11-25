/* TC32 缺少 64 位除法助手；用 32 位半字实现 __udivdi3，供 SoftFloat 单精度除法使用。 */
#include <stdint.h>

typedef union {
	uint64_t u;
	struct {
		uint32_t lo;
		uint32_t hi;
	} w;
} u64_parts;

static void set_bit(u64_parts *q, unsigned int bit)
{
	if (bit < 32) {
		q->w.lo |= (uint32_t)1u << bit;
	} else {
		q->w.hi |= (uint32_t)1u << (bit - 32);
	}
}

static void shl1(u64_parts *r)
{
	uint32_t carry = r->w.hi >> 31;

	r->w.hi = (r->w.hi << 1) | (r->w.lo >> 31);
	r->w.lo = (r->w.lo << 1) | carry;
}

static int ge(u64_parts a, u64_parts b)
{
	if (a.w.hi != b.w.hi) {
		return a.w.hi > b.w.hi;
	}
	return a.w.lo >= b.w.lo;
}

static void sub(u64_parts *a, u64_parts b)
{
	uint32_t borrow = (a->w.lo < b.w.lo) ? 1u : 0u;

	a->w.lo -= b.w.lo;
	a->w.hi = a->w.hi - b.w.hi - borrow;
}

static uint64_t divmod64(uint64_t n, uint64_t d, u64_parts *rem_out)
{
	u64_parts q = { .u = 0 };
	u64_parts r = { .u = 0 };
	u64_parts nn = { .u = n };
	u64_parts dd = { .u = d };
	int i;

	if (dd.u == 0) {
		return 0;
	}
	for (i = 63; i >= 0; i--) {
		uint32_t bit;

		shl1(&r);
		if (i >= 32) {
			bit = (nn.w.hi >> (i - 32)) & 1u;
		} else {
			bit = (nn.w.lo >> i) & 1u;
		}
		r.w.lo |= bit;
		if (ge(r, dd)) {
			sub(&r, dd);
			set_bit(&q, (unsigned int)i);
		}
	}
	if (rem_out) {
		*rem_out = r;
	}
	return q.u;
}

uint64_t __udivdi3(uint64_t n, uint64_t d)
{
	return divmod64(n, d, 0);
}

uint64_t __umoddi3(uint64_t n, uint64_t d)
{
	u64_parts r;

	(void)divmod64(n, d, &r);
	return r.u;
}
