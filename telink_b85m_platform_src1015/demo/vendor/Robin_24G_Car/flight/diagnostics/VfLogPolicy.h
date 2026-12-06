#ifndef VF_LOG_POLICY_H
#define VF_LOG_POLICY_H

#include <types.h>

// 日志格式化和发送的最小整拍余量，试验值 1.5 ms。
#define VF_LOG_MIN_REMAIN_US 1500u
#define VF_LOG_MIN_REMAIN_TICKS \
	(VF_LOG_MIN_REMAIN_US * (CLOCK_SYS_CLOCK_HZ / 1000000u))

// 余量不足时返回 0，调用方保留待发快照。
static inline u8 VfLogHasBudget(u32 now, u32 next_tick)
{
	return ((s32)(next_tick - now) >= (s32)VF_LOG_MIN_REMAIN_TICKS) ? 1u : 0u;
}

#endif
