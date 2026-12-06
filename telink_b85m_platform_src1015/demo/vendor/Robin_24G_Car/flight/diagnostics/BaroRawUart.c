//********************************************************************
/*
 * BaroRawUart.c
 *
 * LPC2623 原始压力串口台架诊断（C_BARO_RAW_UART_DIAG=1 时参与编译）。
 *
 * 数据通路：
 *   LPC2623 压力通道 4 Hz / 8 倍过采样
 *     -> MEAS_CFG 压力就绪位
 *     -> LPC2623_ReadRaw() 有符号原始压力码
 *     -> 板端 tick + 自增 seq
 *     -> UartTrySend("BR1,tick,seq,raw\n")，115200 8N1，忙则丢帧
 *
 * 约束：
 *   - 只发送原始压力码、时间和序号，线路上没有其它诊断文本；
 *   - 未就绪、I2C 读取失败都不发帧，绝不补零或重发上一条样本；
 *   - seq 在每次成功读样后递增，串口忙导致该帧没发出去也照样递增；
 *   - 不读校准系数、不做温补/零点/姿态/高度计算，电机保持停转。
 */
//********************************************************************
#include "FlightConfig.h"

#if C_BARO_RAW_UART_DIAG

#include "BaroRawUart.h"
#include "PressSen_Lpc2623.h"
#include "UserUart.h"

#ifdef BARO_RAW_UART_HOST_TEST
// 主机回归用可控时钟，固件构建仍直接用 24 MHz 板端 tick。
u32 BaroRawUart_TestClock(void);
#define BR_CLOCK() BaroRawUart_TestClock()
#else
#include "driver.h"
#define BR_CLOCK() clock_time()
#endif

// 压力通道原生 4 Hz；软件只在读成功后等满一个完整周期，避免重复读同一转换。
#define BR_SAMPLE_HZ         4u
#define BR_PERIOD_TICKS      ((u32)CLOCK_SYS_CLOCK_HZ / BR_SAMPLE_HZ)
// 到点未就绪时每 5 ms 再看一次状态，检查本身不读压力数据。
#define BR_POLL_TICKS        (((u32)CLOCK_SYS_CLOCK_HZ / 1000u) * 5u)
// 传感器 ID 读取失败 1 s 后重试，重试期间不输出任何文本。
#define BR_CONFIG_RETRY_TICKS ((u32)CLOCK_SYS_CLOCK_HZ)

static u8  s_configured;          // 1 = 4 Hz / OSR8 已下发并启动连续压力测量
static u8  s_config_failed;       // 1 = 上次配置失败，等待重试
static u32 s_retry_tick;          // 配置失败后的重试时刻
static u32 s_next_poll;           // 下一次检查数据就绪的时刻
static u32 s_seq;                 // 每成功读到一条新样本递增一次

// 无符号十进制输出（不依赖 printf，TC32 链接不需要 libgcc）。
static char *br_put_u32(char *p, u32 v)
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
static char *br_put_s32(char *p, s32 v)
{
	if (v < 0) {
		*p++ = '-';
		return br_put_u32(p, (u32)(-(v + 1)) + 1u);
	}
	return br_put_u32(p, (u32)v);
}

void BaroRawUart_Init(void)
{
	s_configured = 0;
	s_config_failed = 0;
	s_retry_tick = 0;
	s_next_poll = 0;
	s_seq = 0;
}

// 只读产品 ID 确认传感器在线，然后设置压力通道 4 Hz / 8 倍过采样。
// 不读取校准系数，省掉温补相关 RAM 和初始化时间。
static void br_configure(u32 now)
{
	if (s_config_failed && (s32)(now - s_retry_tick) < 0) {
		return;
	}
	if (LPC2623_CheckId()) {
		s_config_failed = 1;
		s_retry_tick = now + BR_CONFIG_RETRY_TICKS;
		return;
	}
	LPC2623_rateset(PRESSURE_SENSOR, BR_SAMPLE_HZ, 8);
	// 连续压力测量，不启用温度通道。
	LPC2623_start_continuous(CONTINUOUS_PRESSURE);
	s_config_failed = 0;
	s_configured = 1;
	s_next_poll = now;
}

void BaroRawUart_Process(void)
{
	u32 now = BR_CLOCK();
	u32 tick;
	u32 seq;
	s32 raw;
	char buf[40];
	char *p;

	if (!s_configured) {
		br_configure(now);
		return;
	}

	if ((s32)(now - s_next_poll) < 0) {
		return;
	}

	// PRS_RDY 在压力结果被读取后由传感器清零；读成功后再等一个完整
	// 4 Hz 周期，下一次就绪必然对应新一次转换，实际发送不超过 4 Hz。
	if (!LPC2623_IsPressureReady()) {
		// 未就绪：跳过本次，不补零、不重发。
		s_next_poll = now + BR_POLL_TICKS;
		return;
	}

	if (LPC2623_ReadRaw(&raw)) {
		// 读取失败：不占用序号、不发帧，稍后再试。
		s_next_poll = now + BR_POLL_TICKS;
		return;
	}

	// 成功读样时的板端时钟，和本条样本一起送出。
	tick = BR_CLOCK();
	seq = ++s_seq;
	s_next_poll = tick + BR_PERIOD_TICKS;

	p = buf;
	*p++ = 'B';
	*p++ = 'R';
	*p++ = '1';
	*p++ = ',';
	p = br_put_u32(p, tick);
	*p++ = ',';
	p = br_put_u32(p, seq);
	*p++ = ',';
	p = br_put_s32(p, raw);
	*p++ = '\n';
	*p = 0;

	// 非阻塞发送：串口忙时丢弃本帧，但序号已经在上面递增，主机能看到缺口。
	(void)UartTrySend((unsigned char *)buf, (unsigned char)(p - buf));
}

#endif /* C_BARO_RAW_UART_DIAG */
