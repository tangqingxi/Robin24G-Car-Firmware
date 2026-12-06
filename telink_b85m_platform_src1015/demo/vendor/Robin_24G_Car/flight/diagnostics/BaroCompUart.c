//********************************************************************
/*
 * BaroCompUart.c
 *
 * 高度估计实验：原始气压与定点温补压力逐样本对照。
 *
 * 数据通路：
 *   LPC2623 压力 4 Hz / OSR8、温度 1 Hz / OSR1
 *     -> MEAS_CFG 就绪位
 *     -> LPC2623_ReadTempRaw() 更新最近一次有效原始温度
 *     -> LPC2623_ReadRaw() 读取新压力样本
 *     -> BaroFixed_Compensate01Pa() 用同一温度跑现有定点温补
 *     -> UartTrySend("BC1,tick,seq,raw,temp,temp_tick,comp,valid\n")
 *
 * 约束：
 *   - 每个新压力样本只发一行；温度只用于同一行的温补，不做三点平均；
 *   - 温度从未读到、已过期或温补失败时，原始压力照常发送，comp 字段留空；
 *   - 压力未就绪或读取失败不发帧，不补零、不重发；
 *   - seq 每次成功读到压力样本后递增，串口忙丢帧也递增；
 *   - 不进入飞控/遥控/姿态/高度估计链路，电机保持停转。
 */
//********************************************************************
#include "FlightConfig.h"

#if C_BARO_COMP_UART_DIAG

#include "BaroCompUart.h"
#include "BaroFixed.h"
#include "PressSen_Lpc2623.h"
#include "UserUart.h"

#ifdef BARO_COMP_UART_HOST_TEST
// 主机回归用可控时钟，固件构建仍直接用 24 MHz 板端 tick。
u32 BaroCompUart_TestClock(void);
#define BC_CLOCK() BaroCompUart_TestClock()
#else
#include "driver.h"
#define BC_CLOCK() clock_time()
#endif

#define BC_PRESSURE_HZ        4u
#define BC_PRESSURE_PERIOD    ((u32)CLOCK_SYS_CLOCK_HZ / BC_PRESSURE_HZ)
#define BC_POLL_TICKS         (((u32)CLOCK_SYS_CLOCK_HZ / 1000u) * 5u)
#define BC_CONFIG_RETRY_TICKS ((u32)CLOCK_SYS_CLOCK_HZ)
// 与现有 BaroMeasure 的温度时效一致：1 Hz 温度允许短暂缺样，2.5 s 后过期。
#define BC_TEMP_MAX_AGE_TICKS ((u32)2500 * ((u32)CLOCK_SYS_CLOCK_HZ / 1000u))

static u8  s_configured;          // 1 = 压力/温度配置已下发
static u8  s_config_failed;       // 1 = 传感器 ID 读取失败，等待重试
static u32 s_retry_tick;
static u32 s_next_poll;
static u32 s_seq;

static BaroFixedCal_t s_cal;
static u8  s_have_temp;           // 1 = 至少成功读到过一次原始温度
static s32 s_temp_raw;
static u32 s_temp_tick;

// 无符号十进制输出（不依赖 printf）。
static char *bc_put_u32(char *p, u32 v)
{
	char tmp[10];
	u8 n = 0;

	do {
		tmp[n++] = (char)('0' + (v % 10u));
		v /= 10u;
	} while (v && n < sizeof(tmp));
	while (n) {
		*p++ = tmp[--n];
	}
	return p;
}

// 有符号十进制输出；用 -(v + 1) + 1 处理 INT32_MIN。
static char *bc_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return bc_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return bc_put_u32(p, (u32)v);
}

void BaroCompUart_Init(void)
{
	s_configured = 0;
	s_config_failed = 0;
	s_retry_tick = 0;
	s_next_poll = 0;
	s_seq = 0;
	s_cal.valid = 0;
	s_have_temp = 0;
	s_temp_raw = 0;
	s_temp_tick = 0;
}

// 只做传感器在线检查和通道配置；校准系数读取失败时保留原始压力输出。
static void bc_configure(u32 now)
{
	if (s_config_failed && (s32)(now - s_retry_tick) < 0) {
		return;
	}
	if (LPC2623_CheckId()) {
		s_config_failed = 1;
		s_retry_tick = now + BC_CONFIG_RETRY_TICKS;
		return;
	}
	LPC2623_rateset(PRESSURE_SENSOR, BC_PRESSURE_HZ, 8);
	LPC2623_rateset(TEMPERATURE_SENSOR, 1, 1);
	// 压力+温度连续测量；温度只做 1 Hz 原始值，不做三点平均。
	LPC2623_start_continuous(CONTINUOUS_P_AND_T);
	// 读取出厂系数并按当前 PSR_CFG 计算 KP；失败则温补字段留空。
	if (BaroFixed_LoadCalibration(&s_cal)) {
		s_cal.valid = 0;
	}
	s_config_failed = 0;
	s_configured = 1;
	s_next_poll = now;
}

void BaroCompUart_Process(void)
{
	u32 now = BC_CLOCK();
	u32 tick;
	u32 seq;
	u8 ready = 0;
	u8 comp_ok = 0;
	s32 pressure;
	s32 temp;
	s32 comp = 0;
	char buf[80];
	char *p;

	if (!s_configured) {
		bc_configure(now);
		return;
	}

	if ((s32)(now - s_next_poll) < 0) {
		return;
	}

	// 一次读状态，压力和温度在同一个状态字里，避免重复 I2C 访问。
	if (LPC2623_ReadReady(&ready)) {
		s_next_poll = now + BC_POLL_TICKS;
		return;
	}

	// 温度先读：若压力样本恰好同时就绪，本样本使用这次最新温度。
	if (ready & LPC2623_TEMP_READY) {
		if (LPC2623_ReadTempRaw(&temp) == 0) {
			s_temp_raw = temp;
			s_temp_tick = BC_CLOCK();
			s_have_temp = 1;
		}
	}

	if (!(ready & LPC2623_PRESSURE_READY)) {
		// 只读到温度也立即返回；压力未就绪不补帧。
		s_next_poll = now + BC_POLL_TICKS;
		return;
	}

	if (LPC2623_ReadRaw(&pressure)) {
		// 压力读取失败：不占序号、不发帧，稍后重试。
		s_next_poll = now + BC_POLL_TICKS;
		return;
	}

	// 成功读样时的板端时钟；温度时效也按这个 tick 计算。
	tick = BC_CLOCK();
	seq = ++s_seq;
	s_next_poll = tick + BC_PRESSURE_PERIOD;

	if (s_have_temp
			&& (u32)(tick - s_temp_tick) <= BC_TEMP_MAX_AGE_TICKS) {
		if (BaroFixed_Compensate01Pa(pressure, s_temp_raw,
									 &s_cal, &comp) == BARO_FIXED_OK) {
			comp_ok = 1;
		}
	}

	p = buf;
	*p++ = 'B';
	*p++ = 'C';
	*p++ = '1';
	*p++ = ',';
	p = bc_put_u32(p, tick);
	*p++ = ',';
	p = bc_put_u32(p, seq);
	*p++ = ',';
	p = bc_put_s32(p, pressure);
	*p++ = ',';

	if (s_have_temp) {
		p = bc_put_s32(p, s_temp_raw);
		*p++ = ',';
		p = bc_put_u32(p, s_temp_tick);
		*p++ = ',';
	} else {
		// 还没有有效温度：temp、temp_tick 两个字段留空。
		*p++ = ',';
		*p++ = ',';
	}

	if (comp_ok) {
		p = bc_put_s32(p, comp);
	}
	*p++ = ',';
	*p++ = comp_ok ? '1' : '0';
	*p++ = '\n';
	*p = 0;

	// 非阻塞发送：忙时丢帧，但序号已在上面递增，主机能看到缺口。
	(void)UartTrySend((unsigned char *)buf, (unsigned char)(p - buf));
}

#endif /* C_BARO_COMP_UART_DIAG */
