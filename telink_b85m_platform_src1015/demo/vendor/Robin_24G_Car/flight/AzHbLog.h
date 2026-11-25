#ifndef AZ_HB_LOG_H
#define AZ_HB_LOG_H

#include <types.h>

// COM12 非阻塞 CSV 日志；发送忙时只记丢帧，不等待。
void AzHbLog_Init(void);
void AzHbLog_Az(u32 tick, u32 seq, s32 az_mm_s2, u8 valid,
				u8 att_ready, u8 imu_valid);
void AzHbLog_Hb(u32 tick, u32 seq, s32 hb_mm, u8 valid, u8 zero_ready);
u32 AzHbLog_GetTxDrop(void);
void AzHbLog_Stats(u32 now_tick, u32 pwm_max_ticks, u32 full_max_ticks,
				   u32 remain_min_ticks, u32 missed_ticks,
				   u32 az_dropped, u32 hb_dropped);

#endif
