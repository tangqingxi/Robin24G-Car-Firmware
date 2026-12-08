#include "FlightConfig.h"
#include "AttitudeTelemetry.h"
#include <string.h>

extern volatile unsigned char uart_send_end;
u8 UartTrySend(unsigned char *dat, unsigned char len);
#ifndef FLIGHT_HOST_TEST
unsigned char *UartIdleTxBuffer(void);
#else
static char s_test_frame[80];
#endif

#define ATT_TELEM_MS 100u
#define ATT_TELEM_TICKS (ATT_TELEM_MS * FLIGHT_TICKS_PER_MS)

static u32 s_clock_tick;
static u32 s_elapsed_ms;
static u8 s_due;

static char *att_put_u32(char *p, u32 value)
{
	char digits[10];
	u8 count = 0;

	do {
		digits[count++] = (char)('0' + value % 10u);
		value /= 10u;
	} while (value);
	while (count) *p++ = digits[--count];
	return p;
}

static u8 att_send(u32 t_ms, const euler_q_t *att)
{
	static const char prefix[] = "ATT t=";
	static const char fields[] = " rdy=1 q=";
#ifdef FLIGHT_HOST_TEST
	char *frame = s_test_frame;
#else
	char *frame = (char *)UartIdleTxBuffer();
	if (!frame) return 0;
#endif
	char *p = frame;

	memcpy(p, prefix, sizeof(prefix) - 1u);
	p = att_put_u32(p + sizeof(prefix) - 1u, t_ms);
	memcpy(p, fields, sizeof(fields) - 1u);
	p += sizeof(fields) - 1u;
	for (u8 i = 0; i < 4; ++i) {
		s32 value = att->q[i];
		if (value < 0) {
			*p++ = '-';
		}
		p = att_put_u32(p, value < 0 ? 0u - (u32)value : (u32)value);
		*p++ = i == 3 ? '\n' : '/';
	}
	return UartTrySend((unsigned char *)frame, (unsigned char)(p - frame));
}

void AttitudeTelemetry_Init(u32 now)
{
	s_clock_tick = now;
	s_elapsed_ms = 0;
	s_due = 0;
}

void AttitudeTelemetry_Service(u32 now, const euler_q_t *att)
{
	u32 elapsed = now - s_clock_tick;

	// 即使姿态未就绪或 UART 忙，也更新时基以跨越硬件 tick 回绕。
	if (elapsed >= ATT_TELEM_TICKS) {
		u32 elapsed_ms = elapsed / FLIGHT_TICKS_PER_MS;
		u32 ticks = elapsed_ms * FLIGHT_TICKS_PER_MS;
		s_elapsed_ms += elapsed_ms;
		s_clock_tick += ticks;
		elapsed -= ticks;
		s_due = 1;
	}
	if (s_due && att && att->ready && uart_send_end) {
		// 忙时留待后续控制拍，发送当时的新姿态，不排队重发旧样本。
		if (att_send(s_elapsed_ms + elapsed / FLIGHT_TICKS_PER_MS, att)) {
			s_due = 0;
		}
	}
}
