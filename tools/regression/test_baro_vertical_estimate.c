/*
 * 通过实际 K3 估计器验证 5 Hz 高度低通、130 点滑动拟合、时序和恢复。
 * 高度按 1/65536 m 编码，垂速按 1/65536 m/s 编码；气压输入 64 Hz，
 * 控制步长由 FLIGHT_PERIOD_TICKS 决定。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "BaroVerticalEstimate.h"
#include "FlightConfig.h"

#define ZERO_VALID 0x03u
#define RECOVERED  0x0Bu
#define POINTS     130
#define PI         3.14159265358979323846

static u32 now = 0xFFF00000u;
static u32 seq;

static void require(int condition, const char *what)
{
	if (!condition) {
		printf("FAIL %s\n", what);
		exit(1);
	}
}

static void feed(s32 hb, u8 flags)
{
	BaroVerticalEstimate_OnSample(now, ++seq, hb, flags);
}

static u8 read_control(s32 *h, s32 *vz)
{
	return BaroVerticalEstimate_GetControl(now, h, vz, NULL);
}

/* 批量参考：把 1/65536 m 计数换回 mm，计算 130 点滑动斜率，单位 mm/s。 */
static double reference_slope(const s32 height[], unsigned long sample)
{
	double covariance2 = 0;

	for (int i = 0; i < POINTS; i++) {
		unsigned long index = (sample + 1 + i) % POINTS;
		double height_mm = round(height[index] * (1000.0 / 65536.0));
		covariance2 += (2 * i - (POINTS - 1)) * height_mm;
	}
	return 1.2 * covariance2 / (POINTS * (POINTS * POINTS - 1));
}

static void ramp(int mm_s)
{
	s32 height[POINTS];
	s32 h, vz;
	int pressure_ticks = 0;

	BaroVerticalEstimate_Init();
	for (unsigned long i = 0; i < 700; i++) {
		if (!i || pressure_ticks >= FLIGHT_LOOP_HZ) {
			pressure_ticks %= FLIGHT_LOOP_HZ;
			feed((s32)(mm_s * (double)i / FLIGHT_LOOP_HZ * 65.536), ZERO_VALID);
			/* 相同压力序号的新帧不能覆盖已有有效 HB，避免重复计数。 */
			BaroVerticalEstimate_OnSample(now, seq, 30000, 0);
		}
		BaroVerticalEstimate_Step(now);
		require(read_control(&h, &vz) == (i >= POINTS - 1), "130 point readiness");
		height[i % POINTS] = h;
		if (i >= POINTS - 1) {
			double actual = vz / 65536.0;
			require(fabs(actual - reference_slope(height, i)) < 0.00052,
					"rolling slope vs batch reference");
		}
		BaroVerticalEstimate_Step(now);
		read_control(NULL, &h);
		require(h == vz, "duplicate control tick");
		now += FLIGHT_PERIOD_TICKS;
		pressure_ticks += 64;
	}
	require(fabs(vz / 65536.0 - mm_s / 1000.0) < 0.005, "ramp speed and sign");
	now += 3 * FLIGHT_PERIOD_TICKS;
	feed(0, ZERO_VALID);
	BaroVerticalEstimate_Step(now);
	require(!read_control(NULL, &vz) && !vz, "missed tick resets fit");
}

/* 连续上升、短时缺样、断流、恢复和最终超时。 */
static void climb_dropout(void)
{
	s32 h, vz;
	int since_sample = 0;

	BaroVerticalEstimate_Init();
	for (int i = 0; i < 900; i++) {
		if (!i || since_sample >= 4) {
			feed((s32)(500.0 * i / FLIGHT_LOOP_HZ * 65.536), ZERO_VALID);
			since_sample = 0;
		}
		BaroVerticalEstimate_Step(now);
		if (i >= 800) {
			require(read_control(&h, &vz) == 1, "climb valid before dropout");
			require(fabs(vz / 65536.0 - 0.5) < 0.005, "climb speed");
		}
		now += FLIGHT_PERIOD_TICKS;
		since_sample++;
	}

	// 短时缺样：继续按 5 ms 控制拍推进，但没有新气压样本；
	// 10 ms 仍在允许的采样间隔内，估计保持有效。
	for (int k = 0; k < 2; k++) {
		BaroVerticalEstimate_Step(now);
		now += FLIGHT_PERIOD_TICKS;
	}
	require(read_control(&h, &vz) == 1, "short missing samples stay valid");

	// 断流 1 s：停止推进旧高度，GetControl 必须标为陈旧。
	for (int i = 0; i < 200; i++) {
		BaroVerticalEstimate_Step(now);
		now += FLIGHT_PERIOD_TICKS;
	}
	require(!read_control(&h, &vz), "1 s dropout is stale");
	require(fabs(vz / 65536.0 - 0.5) < 0.005,
			"stale keeps last measured speed");

	// 恢复：新样本重建窗口，填满 130 点后才重新有效，垂速应为 0。
	for (int i = 0; i < 140; i++) {
		if (!i || (i % 4) == 0) {
			feed((s32)(500.0 * 900 / FLIGHT_LOOP_HZ * 65.536),
				 ZERO_VALID);
		}
		BaroVerticalEstimate_Step(now);
		if (i < 129) {
			require(!read_control(NULL, NULL), "recovery refills window");
		}
		now += FLIGHT_PERIOD_TICKS;
	}
	require(read_control(&h, &vz) == 1, "recovery valid after refill");
	require(fabs(vz) < 300, "recovered speed near zero");

	// 超过原有 2.5 s 上限：清空高度和垂速。
	now += (C_BARO_MAX_AGE_MS + 1u) * FLIGHT_TICKS_PER_MS;
	BaroVerticalEstimate_Step(now);
	require(!read_control(&h, &vz) && !h && !vz,
			"final timeout clears estimate");
}

int main(void)
{
	s32 h, vz;
	double sin_sum = 0, cos_sum = 0;

	/* 5 Hz 高度低通系数约 0.145，按 1/65536 计数为 9509。 */
	require(BaroVerticalEstimate_GetHeightAlphaQ16() == 9509, "5 Hz Q16 alpha");
	BaroVerticalEstimate_Init();
	for (int i = 0; i < 1000; i++) {
		double phase = 2 * PI * 5 * i / FLIGHT_LOOP_HZ;
		feed((s32)(sin(phase) * 65536), ZERO_VALID);
		BaroVerticalEstimate_Step(now);
		read_control(&h, NULL);
		if (i >= 200) {
			sin_sum += h * sin(phase);
			cos_sum += h * cos(phase);
		}
		now += FLIGHT_PERIOD_TICKS;
	}
	double gain = 2 * hypot(sin_sum, cos_sum) / (800 * 65536.0);
	/* 5 Hz 正弦输入经高度低通后幅值应降到约 -3 dB（0.707）。 */
	require(fabs(gain - 0.7071) < 0.001, "5 Hz height -3 dB");

	ramp(500);
	ramp(-250);
	climb_dropout();

	now += FLIGHT_PERIOD_TICKS;
	feed(40000, 0);
	BaroVerticalEstimate_Step(now);
	/* 无效压力必须清空估计，不能沿用上一拍高度和垂速。 */
	require(!read_control(&h, &vz) && !h && !vz, "invalid pressure clears estimate");
	now += FLIGHT_PERIOD_TICKS;
	for (int i = 0; i < POINTS; i++) {
		if (i % 3 == 0) feed(40000, i ? ZERO_VALID : RECOVERED);
		BaroVerticalEstimate_Step(now);
		require(read_control(&h, &vz) == (i == POINTS - 1) && h == 40000 && !vz,
				"recovery aligns and refills");
		now += FLIGHT_PERIOD_TICKS;
	}
	/* 超过最大样本年龄后，即使还没到下一次 Step 也必须立即失效。 */
	now += (C_BARO_MAX_AGE_MS + 1u) * FLIGHT_TICKS_PER_MS;
	require(!read_control(NULL, NULL), "age enforced even before next step");
	BaroVerticalEstimate_Step(now);
	require(!read_control(&h, &vz) && !h && !vz, "expired window cleared");

	printf("PASS vertical estimate: 5 Hz gain %.4f, 130 points, reference slope, age and recovery\n", gain);
	return 0;
}
