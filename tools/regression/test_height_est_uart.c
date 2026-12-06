/*
 * 高度估计台架固件回归：真实 HeightEstUart + BaroFixed + BaroAltitude +
 * TwoStage + K3Baro，模拟 IMU/姿态/垂直加速度/传感器/时钟/串口。
 *
 * 覆盖：
 *   - 32 个有效压力样本置零（约 8 s），置零前后三条高度的有效标志；
 *   - 固定参考温度和实时温补两条气压高度；
 *   - 两级互补融合高度/垂速在零点和 IMU 偏置就绪后有效；
 *   - BP/BA/BH/BI/BS/BT 帧字段、帧长极值和串口忙丢帧；
 *   - 压力序号在丢帧后仍递增；
 *   - IMU 样本晚于本拍起点时，BH/BI 仍用采样完成后的时钟判断有效。
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "HeightEstUart.h"
#include "BaroFixed.h"
#include "PressSen_Lpc2623.h"
#include "AttitudeEstimate.h"
#include "VerticalAccel.h"
#include "ImuMeasure.h"

#define PERIOD 120000u          /* 200 Hz */
#define PRESS_PERIOD 6000000u   /* 4 Hz */
#define TEMP_PERIOD 24000000u   /* 1 Hz */
#define HE_I32_MIN (-2147483647 - 1)
#define HE_I32_MAX 2147483647

volatile unsigned char uart_send_end = 1;

static u32 now_tick;
static u32 query_tick;
static u8 press_ready;
static u8 temp_ready;
static u8 uart_busy;
static u8 cal_fail;
static s32 raw_value;
static s32 temp_value;
static u8 pressure_rate;
static u8 pressure_osr;
static u8 temp_rate;
static u8 temp_osr;
static u8 start_mode;

static char bp_lines[160][96];
static int bp_count;
static char last_ba[96];
static char last_bh[96];
static char last_bi[96];
static char last_bs[96];
static char last_bt[96];
static unsigned tx_calls;
static unsigned tx_ok;

static const u8 cal_block[LPC2623_CALIB_BYTES] = {
	0, 0, 0, 0, 0, 0,
	0xFF, 0xFF, 0xF0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0
};

u32 HeightEstUart_TestClock(void)
{
	// Process 开始时返回本拍起点；IMU 采样后由桩函数推进到样本时刻。
	return query_tick;
}

u8 t3488_bench_init(u8 lpf_sel, u8 *lpf_rb)
{
	(void)lpf_sel;
	if (lpf_rb) *lpf_rb = 0;
	return 0;
}

u8 LPC2623_CheckId(void) { return 0; }

void LPC2623_rateset(u8 sensor, u8 rate, u8 oversampling)
{
	if (sensor == PRESSURE_SENSOR) {
		pressure_rate = rate;
		pressure_osr = oversampling;
	} else if (sensor == TEMPERATURE_SENSOR) {
		temp_rate = rate;
		temp_osr = oversampling;
	}
}

void LPC2623_start_continuous(u8 mode) { start_mode = mode; }

u8 LPC2623_ReadReady(u8 *bits)
{
	*bits = (u8)(press_ready | temp_ready);
	return 0;
}

u8 LPC2623_ReadTempRaw(s32 *raw)
{
	if (!temp_ready) return 1;
	temp_ready = 0;
	*raw = temp_value;
	return 0;
}

u8 LPC2623_ReadRaw(s32 *raw)
{
	if (!press_ready) return 1;
	press_ready = 0;
	*raw = raw_value;
	return 0;
}

u8 LPC2623_ReadCalibration(u8 block[LPC2623_CALIB_BYTES], u8 *cfg)
{
	if (cal_fail) return 1;
	memcpy(block, cal_block, LPC2623_CALIB_BYTES);
	*cfg = 0x23;
	return 0;
}

void ImuMeasure_Init(ImuMeasure *m) { memset(m, 0, sizeof(*m)); }

u8 ImuMeasure_Update(ImuMeasure *m, ImuSample *out)
{
	(void)m;
	// 模拟 IMU 样本比本拍起点晚 2 ms 到达，遥测随后再查询时钟。
	out->tick = now_tick + 2000u;
	query_tick = out->tick;
	out->dt_ticks = PERIOD;
	out->acc_mg[0] = 0;
	out->acc_mg[1] = 0;
	out->acc_mg[2] = -1000;
	out->acc_pre_lpf_mg[0] = 0;
	out->acc_pre_lpf_mg[1] = 0;
	out->acc_pre_lpf_mg[2] = -1000;
	out->gyro_q10[0] = 0;
	out->gyro_q10[1] = 0;
	out->gyro_q10[2] = 0;
	out->raw_acc[0] = 1;
	out->raw_acc[1] = 2;
	out->raw_acc[2] = 3;
	out->valid = 1;
	return 0;
}

void AttitudeEstimate_Init(AttitudeEstimate *a) { memset(a, 0, sizeof(*a)); }
void AttitudeEstimate_Reset(AttitudeEstimate *a) { memset(a, 0, sizeof(*a)); }

u8 AttitudeEstimate_Update(AttitudeEstimate *a, const s32 acc_mg[3],
						   const s32 gyro_q10[3], u32 tick, u32 dt_ticks)
{
	(void)a; (void)acc_mg; (void)gyro_q10; (void)tick; (void)dt_ticks;
	return 1;
}

u8 AttitudeEstimate_IsReady(const AttitudeEstimate *a) { (void)a; return 1; }

const euler_q_t *AttitudeEstimate_GetState(const AttitudeEstimate *a)
{
	static euler_q_t q;
	(void)a;
	q.q[0] = 32768;
	q.q[1] = 0;
	q.q[2] = 0;
	q.q[3] = 0;
	return &q;
}

void VerticalAccel_Init(VerticalAccel *a) { memset(a, 0, sizeof(*a)); }

u8 VerticalAccel_Update(VerticalAccel *a, const euler_q_t *q,
						const s32 acc_mg[3], u32 imu_tick,
						u32 imu_sequence, u8 att_ready, u8 imu_valid)
{
	(void)q; (void)acc_mg; (void)imu_sequence; (void)att_ready; (void)imu_valid;
	a->az_mm_s2 = 0;
	a->imu_tick = imu_tick;
	a->valid = 1;
	return 1;
}

u8 Euler_IsStill(const s32 acc_mg[3], const s32 gyr_q10[3],
				 const s32 prev_acc[3], u8 have_prev)
{
	(void)acc_mg; (void)gyr_q10; (void)prev_acc; (void)have_prev;
	return 1;
}

u8 UartTrySend(unsigned char *dat, unsigned char len)
{
	tx_calls++;
	if (uart_busy) return 0;
	tx_ok++;
	if (len >= 2 && dat[0] == 'B' && dat[1] == 'P' && bp_count < 160) {
		if (len >= sizeof(bp_lines[0])) return 0;
		memcpy(bp_lines[bp_count], dat, len);
		bp_lines[bp_count][len] = 0;
		bp_count++;
	} else if (len >= 2 && dat[0] == 'B' && dat[1] == 'A'
			   && len < sizeof(last_ba)) {
		memcpy(last_ba, dat, len);
		last_ba[len] = 0;
	} else if (len >= 2 && dat[0] == 'B' && dat[1] == 'H'
			   && len < sizeof(last_bh)) {
		memcpy(last_bh, dat, len);
		last_bh[len] = 0;
	} else if (len >= 2 && dat[0] == 'B' && dat[1] == 'I'
			   && len < sizeof(last_bi)) {
		memcpy(last_bi, dat, len);
		last_bi[len] = 0;
	} else if (len >= 2 && dat[0] == 'B' && dat[1] == 'S'
			   && len < sizeof(last_bs)) {
		memcpy(last_bs, dat, len);
		last_bs[len] = 0;
	} else if (len >= 2 && dat[0] == 'B' && dat[1] == 'T'
			   && len < sizeof(last_bt)) {
		memcpy(last_bt, dat, len);
		last_bt[len] = 0;
	}
	return 1;
}

static int get_field(const char *line, int index, char *out, int size)
{
	const char *p = line;
	int i;
	int n = 0;

	for (i = 0; i < index; i++) {
		p = strchr(p, ',');
		if (!p) return 0;
		p++;
	}
	while (*p && *p != ',' && n < size - 1) {
		out[n++] = *p++;
	}
	out[n] = 0;
	return 1;
}

static u32 parse_u32_field(const char *line, int index, int base)
{
	char buf[32];

	if (!get_field(line, index, buf, sizeof(buf))) return 0;
	return (u32)strtoul(buf, NULL, base);
}

static s32 parse_s32_field(const char *line, int index)
{
	char buf[32];

	if (!get_field(line, index, buf, sizeof(buf))) return 0;
	return (s32)strtol(buf, NULL, 10);
}

static void reset_case(void)
{
	int i;

	now_tick = 0;
	query_tick = 0;
	press_ready = 0;
	temp_ready = 0;
	uart_busy = 0;
	cal_fail = 0;
	raw_value = 1390000;
	temp_value = 93000;
	pressure_rate = 0;
	pressure_osr = 0;
	temp_rate = 0;
	temp_osr = 0;
	start_mode = 0;
	bp_count = 0;
	last_ba[0] = last_bh[0] = last_bi[0] = 0;
	last_bs[0] = last_bt[0] = 0;
	tx_calls = 0;
	tx_ok = 0;
	for (i = 0; i < 160; i++) bp_lines[i][0] = 0;
}

static void run_to(u32 end_tick)
{
	u32 t;

	for (t = 0; t <= end_tick; t += PERIOD) {
		now_tick = t;
		query_tick = t;
		// 传感器 ready 保持到读走；采样周期到期只重新置位，不在每拍清除。
		if (t && (t % PRESS_PERIOD) == 0) {
			press_ready = LPC2623_PRESSURE_READY;
		}
		if (t && (t % TEMP_PERIOD) == 0) {
			temp_ready = LPC2623_TEMP_READY;
		}
		// 串口忙窗口会丢掉落在此窗口内的 BP/BA/BH/BI 帧。
		// 覆盖一个实际压力采样窗口（约 250.8 s），确保落在 BP 发送拍上。
		uart_busy = (t >= 250800000u && t < 251000000u) ? 1 : 0;
		raw_value = 1390000 - ((t >= 9500000u) ? 2000 : 0);
		temp_value = 93000 + (s32)(t / TEMP_PERIOD);
		HeightEstUart_Process();
	}
}

static void run_no_pressure(u32 duration_ticks)
{
	u32 end = now_tick + duration_ticks;
	u32 t;

	for (t = now_tick + PERIOD; t <= end; t += PERIOD) {
		now_tick = t;
		query_tick = t;
		press_ready = 0;
		temp_ready = 0;
		uart_busy = 0;
		HeightEstUart_Process();
	}
}

static void test_frames(void)
{
	char buf[128];
	s32 q[4] = { HE_I32_MIN, HE_I32_MAX, -1, 0 };
	s16 acc[3] = { -32768, 32767, 0 };
	u16 n;

	n = HeightEstUart_TestFormatBp(buf, 0xFFFFFFFFu, 0xFFFFFFFFu, HE_I32_MIN,
								   1, HE_I32_MIN, 0xFFFFFFFFu, 1, HE_I32_MIN,
								   1, HE_I32_MIN, 1, HE_I32_MIN, 0xFFu);
	assert(n <= 96 && buf[n - 1] == '\n');
	n = HeightEstUart_TestFormatBa(buf, 0xFFFFFFFFu, 0xFFFFFFFFu, q, acc, 1);
	assert(n <= 96 && buf[n - 1] == '\n');
	n = HeightEstUart_TestFormatBh(buf, 0xFFFFFFFFu, 0xFFFFFFFFu,
								   HE_I32_MIN, HE_I32_MIN, HE_I32_MIN,
								   HE_I32_MIN, 0x7Fu);
	assert(n <= 96 && buf[n - 1] == '\n');
	n = HeightEstUart_TestFormatBi(buf, 0xFFFFFFFFu, 0xFFFFFFFFu,
								   0xFFFFFFFFu, HE_I32_MIN, HE_I32_MIN,
								   HE_I32_MIN, 0xFFFFFFFFu, 0xFFu);
	assert(n <= 96 && buf[n - 1] == '\n');
	n = HeightEstUart_TestFormatBs(buf, 0xFFFFFFFFu, 0xFFFFFFFFu,
								   32, 1, 1, 1, 1, 0xFFFFFFFFu,
								   0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu,
								   0xFFFFFFFFu);
	assert(n <= 96 && buf[n - 1] == '\n');
	n = HeightEstUart_TestFormatBt(buf, 0xFFFFFFFFu, 0xFFFFFFFFu,
								   0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu,
								   0xFFFFFFFFu, 0xFFFFFFFFu);
	assert(n <= 96 && buf[n - 1] == '\n');
}

int main(void)
{
	u32 first_seq;
	u32 last_seq;
	u32 tx_drop;
	u32 valid;
	char f[32];
	u8 zero_n;
	u8 zero_ready;
	u8 imu_ready;
	u8 bias_ready;
	u8 cal_valid;
	const char *last_bp;

	test_frames();

	reset_case();
	HeightEstUart_Init();
	run_to(288000000u);

	assert(pressure_rate == 4 && pressure_osr == 8);
	assert(temp_rate == 1 && temp_osr == 1);
	assert(start_mode == CONTINUOUS_P_AND_T);
	assert(bp_count > 30);
	assert(tx_ok > 0);
	assert(last_bs[0] && last_bt[0] && last_ba[0]);
	assert(last_bh[0] && last_bi[0]);

	// IMU 样本比本拍起点晚 2 ms；BH/BI 查询必须用更新后的时钟，
	// 初始化完成后 valid 位应为 1，而不是被无符号回绕误判为过期。
	{
		u32 bh_flags = parse_u32_field(last_bh, 7, 10);
		u32 bi_flags = parse_u32_field(last_bi, 8, 10);

		assert(bh_flags & 0x01u);
		assert(bi_flags & 0x01u);
		assert(bi_flags & 0x80u);
		assert(!(bh_flags & 0x80u));
		assert((bh_flags & 0x02u) && (bh_flags & 0x04u));
		assert(bh_flags & 0x20u);
	}

	// 置零完成：32 个有效压力样本，约 8 s。
	get_field(last_bs, 3, f, sizeof(f));
	zero_n = (u8)strtoul(f, NULL, 10);
	get_field(last_bs, 4, f, sizeof(f));
	zero_ready = (u8)strtoul(f, NULL, 10);
	get_field(last_bs, 5, f, sizeof(f));
	imu_ready = (u8)strtoul(f, NULL, 10);
	get_field(last_bs, 6, f, sizeof(f));
	bias_ready = (u8)strtoul(f, NULL, 10);
	get_field(last_bs, 7, f, sizeof(f));
	cal_valid = (u8)strtoul(f, NULL, 10);
	assert(zero_n == 32 && zero_ready == 1);
	assert(imu_ready == 1 && bias_ready == 1 && cal_valid == 1);

	// 最后一个 BP：固定/实时高度、融合标志都应有效，且高度为负（向上）。
	last_bp = bp_lines[bp_count - 1];
	valid = parse_u32_field(last_bp, 9, 10);
	assert((valid & 0x01u) && (valid & 0x02u) && (valid & 0x04u));
	assert((valid & 0x08u) && (valid & 0x10u) && (valid & 0x20u));
	assert(valid & 0x40u);
	assert((valid & 0x80u) != 0);
	assert(parse_s32_field(last_bp, 7) < 0);
	assert(parse_s32_field(last_bp, 8) < 0);

	// 真正停止气压超过 2.5 s：BH/BI 仍更新，但 valid 必须清零并置过期位。
	run_no_pressure(3u * CLOCK_SYS_CLOCK_HZ);
	{
		u32 bh_flags = parse_u32_field(last_bh, 7, 10);
		u32 bi_flags = parse_u32_field(last_bi, 8, 10);

		assert(!(bh_flags & 0x01u) && (bh_flags & 0x10u));
		assert(!(bi_flags & 0x01u) && (bi_flags & 0x10u));
	}

	// 串口忙一个窗口：BP 序号仍有缺口，BS 记录到丢帧。
	first_seq = parse_u32_field(bp_lines[0], 2, 10);
	last_seq = parse_u32_field(bp_lines[bp_count - 1], 2, 10);
	assert(last_seq - first_seq + 1u > (u32)bp_count);
	tx_drop = parse_u32_field(last_bs, 12, 10);
	assert(tx_drop >= 1);

	printf("PASS height est uart: zero 32 samples, BP heights, BH/BI valid, "
		   "frame lengths, uart drop/seq gap\n");
	printf("RESULT OK\n");
	return 0;
}
