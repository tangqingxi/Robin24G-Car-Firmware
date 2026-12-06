/*
 * 64 Hz B6 打包溢出回归。
 *
 * 用实际 Baro64Est.c 的 B6 发送路径，验证约 ±33 m 高度、Q16 转 mm 的
 * 溢出边界和符号；同时复测 8 s 置零、±850 mm 和回零的收敛结果。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "Baro64Est.h"
#include "FlightConfig.h"

volatile unsigned char uart_send_end = 1;
static u32 g_now;
static u32 g_seq;
static char g_last[128];
static u32 g_len;

unsigned int clock_time(void) { return g_now; }

unsigned char UartTrySend(unsigned char *dat, unsigned char len)
{
	if (len >= sizeof(g_last)) return 0;
	memcpy(g_last, dat, len);
	g_last[len] = 0;
	g_len = len;
	return 1;
}

typedef struct {
	int seq;
	int pwm[4];
	int hb;
	int h;
	int vz;
	int p;
	int dt;
	int flags;
	u32 ptick;
} b6_frame_t;

static int parse_last(b6_frame_t *f)
{
	if (strncmp(g_last, "B6,", 3) != 0) return 0;
	return sscanf(g_last + 3,
				  "%*[^,],%d,%d,%d,%d,%d,%d,%d,%d,%d,%x,%d,%d",
				  &f->seq, &f->pwm[0], &f->pwm[1], &f->pwm[2], &f->pwm[3],
				  &f->hb, &f->h, &f->vz, &f->p, &f->ptick, &f->dt,
				  &f->flags) == 12;
}

// 主机侧参考换算，使用 64 位乘，仅用于核对板端 B6 字段。
static s32 ref_q16_to_mm(s32 q16)
{
	long long num = (long long)q16 * 1000;

	if (num >= 0) return (s32)((num + 32768) / 65536);
	return -(s32)(((-num) + 32768) / 65536);
}

// 按 64 Hz 喂入固定压力，并让 Service 正常产生 B6。
static void run_pressure(u32 *tick, s32 pressure, u32 samples)
{
	for (u32 i = 0; i < samples; i++) {
		BaroMeasureSample s = {0};

		*tick += FLIGHT_TICKS_PER_MS * 1000u / 64u;
		g_now = *tick;
		s.pressure_01pa = pressure;
		s.tick = *tick;
		s.sequence = ++g_seq;
		Baro64Est_OnSample(*tick, &s);
		Baro64Est_Service(*tick, (const u16[]){120, 121, 122, 123});
	}
}

static void check_frame(b6_frame_t *f)
{
	assert(parse_last(f));
	assert(g_len > 0 && g_len < 96);
	assert(g_last[g_len - 1] == '\n');
}

// 检查一段保持后的 B6：原始高度和滤波高度都在期望附近，垂速不超门限。
static void check_hold(const char *name, s32 expect_mm, int vz_limit)
{
	b6_frame_t f;
	s32 hb_q16, h_q16, vz_q16;

	check_frame(&f);
	Baro64Est_GetQ16(&hb_q16, &h_q16, &vz_q16);
	assert(f.hb == ref_q16_to_mm(hb_q16));
	assert(hb_q16 >= 0 ? f.hb >= 0 : f.hb < 0);
	printf("%s hb=%d h=%d vz=%d\n", name, f.hb, f.h, f.vz);
	assert(f.h >= expect_mm - 2 && f.h <= expect_mm + 2);
	assert(f.vz >= -vz_limit && f.vz <= vz_limit);
}

int main(void)
{
	u32 tick = 0x7FFF0000u;   // 接近回绕但留出足够余量
	b6_frame_t f;
	const s32 zero_pa = 1000000;

	Baro64Est_Init(tick);
	g_now = tick;

	// 8 s 静置建立零点；多给几条样本保证从首样本起满 8000 ms。
	run_pressure(&tick, zero_pa, 8u * 64u + 8u);
	check_frame(&f);
	assert(f.hb == 0 && f.h == 0 && f.vz == 0);
	assert(f.flags & 0x03u);

	// +850 mm：压力少 100 个 0.1 Pa；保持 12 s 后再保持 12 s 应回到 0 mm/s。
	run_pressure(&tick, zero_pa - 100, 12u * 64u);
	check_hold("+850", 850, 5);
	run_pressure(&tick, zero_pa - 100, 12u * 64u);
	check_hold("+850 hold", 850, 2);

	// 回零。
	run_pressure(&tick, zero_pa, 12u * 64u);
	check_hold("zero", 0, 5);
	run_pressure(&tick, zero_pa, 12u * 64u);
	check_hold("zero hold", 0, 2);

	// −850 mm。
	run_pressure(&tick, zero_pa + 100, 12u * 64u);
	check_hold("-850", -850, 5);
	run_pressure(&tick, zero_pa + 100, 12u * 64u);
	check_hold("-850 hold", -850, 2);

	// 回零后测试 Q16 转 mm 的溢出边界两侧。
	run_pressure(&tick, zero_pa, 12u * 64u);
	check_hold("zero before boundary", 0, 5);

	// 边界下方：3855 个计数对应 +32767 mm。
	run_pressure(&tick, zero_pa - 3855, 20u * 64u);
	check_hold("+32767", 32767, 5);

	// 边界上方：3856 个计数对应 +32776 mm，旧版此处会翻成负数。
	run_pressure(&tick, zero_pa - 3856, 20u * 64u);
	check_hold("+32776", 32776, 5);

	// 约 +33 m：3883 个计数对应 +33005 mm。
	run_pressure(&tick, zero_pa - 3883, 20u * 64u);
	check_hold("+33005", 33005, 5);

	// 回到零点，验证大高度阶跃后仍能回零。
	run_pressure(&tick, zero_pa, 20u * 64u);
	check_hold("zero after +33m", 0, 5);
	run_pressure(&tick, zero_pa, 12u * 64u);
	check_hold("zero after +33m hold", 0, 2);

	// 约 −33 m：压力多 3883 个计数。
	run_pressure(&tick, zero_pa + 3883, 20u * 64u);
	check_hold("-33005", -33005, 5);
	run_pressure(&tick, zero_pa + 3883, 12u * 64u);
	check_hold("-33005 hold", -33005, 2);

	// 负向边界。
	run_pressure(&tick, zero_pa + 3856, 20u * 64u);
	check_hold("-32776", -32776, 5);

	// 高度差分乘法压力测试：稀疏 800 ms 采样叠加大压力阶跃，滤波高度
	// 单拍跳变超过 32.8 m；旧版 diff * 1000 会溢出并把垂速符号翻反。
	{
		u32 t = tick + 800u * FLIGHT_TICKS_PER_MS;
		BaroMeasureSample s = {0};

		g_now = t;
		s.pressure_01pa = zero_pa - 23529;   // 约 200 m
		s.tick = t;
		s.sequence = ++g_seq;
		Baro64Est_OnSample(t, &s);
		Baro64Est_Service(t, (const u16[]){120, 121, 122, 123});
		check_frame(&f);
		printf("sparse +200m first vz=%d\n", f.vz);
		assert(f.vz > 0);
	}

	printf("PASS baro64 b6 overflow: 33m, 32767/32776 boundary, 850/zero, sign\n");
	printf("RESULT OK\n");
	return 0;
}
