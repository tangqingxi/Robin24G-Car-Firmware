#ifndef VF_LOG_FORMAT_H
#define VF_LOG_FORMAT_H

#include <types.h>

// 统一格式化为 17 列 CSV；返回含换行长度，0 表示超长或参数无效。
u8 VfLog_Format(char *buf, u8 cap, const char *kind, u32 tick, u32 seq,
				s32 hb_mm, s32 h_q16, s32 vz_q16, s32 az_q16,
				s32 bias_q16, u8 ready, u8 valid,
				s32 raw_pressure, s32 comp_pressure, s32 raw_temp,
				u32 temp_tick, u32 not_ready, u32 read_fail,
				u32 defer_count);
u8 VfLog_FormatHeader(char *buf, u8 cap);

#endif
