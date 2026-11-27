#include <stdio.h>
#include "StateStats.h"

static u32 t;
static void step(u8 armed, u16 base, u16 pwm, u8 ready, u32 hb)
{
	t += 120000u;
	StateStats_Update(t, armed, base, pwm, pwm, pwm, pwm,
					  0, 0, hb, 0, 0, 1000, 2000, 0, ready);
}

int main(void)
{
	StateStats_Init();
	for (int i = 0; i < 50; i++) step(0, 0, 0, 0, 0);
	if (g_state_stats.slot[0].n != 0) return 1;
	for (int i = 0; i < 1400; i++) step(0, 0, 0, 1, i / 50);
	if (g_state_stats.slot[0].n < 950) { printf("n=%u\n", g_state_stats.slot[0].n); return 1; }
	if (g_state_stats.slot[0].hb_count < 18) return 1;
	// 缓慢推杆超过固定参考，必须重开。
	t = 1000000u;
	step(1, 60, 60, 1, 30);
	for (int i = 0; i < 300; i++) step(1, 60 + i / 30, 60, 1, 30);
	for (int i = 0; i < 1500; i++) step(1, 70, 70, 1, 31);
	if (g_state_stats.slot[1].base_min != 70) return 1;
	if (g_state_stats.slot[1].n == 0) return 1;
	// 完成后上锁仍保留。
	u32 n0 = g_state_stats.slot[0].n;
	for (int i = 0; i < 100; i++) step(0, 0, 0, 1, 60);
	if (g_state_stats.slot[0].n != n0) return 1;
	printf("PASS state stats: ready gate, lock n=%u, slow stick reopen, done retained\n",
		   n0);
	return 0;
}
