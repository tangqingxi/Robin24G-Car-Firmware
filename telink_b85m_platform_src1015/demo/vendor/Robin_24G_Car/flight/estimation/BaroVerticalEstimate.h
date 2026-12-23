#ifndef BARO_VERTICAL_ESTIMATE_H
#define BARO_VERTICAL_ESTIMATE_H

#include <types.h>

/*
 * 垂向气压估计器。
 *
 * 输入：BaroHb 产生的 64 Hz（15.625 ms）温补压力零点差 HB。HB 已折算为
 *       相对开机零点的气压高度，向上为正，单位 m。
 * 调用：200 Hz 控制拍调用 Step；每个新的有效 HB 调用 OnSample。
 * 处理：HB → 一阶低通（截止 C_VERTICAL_HEIGHT_FC_HZ，系数见
 *       BaroVerticalAlpha.h）→ 最近 C_VERTICAL_VZ_WINDOW_POINTS 个滤后
 *       高度点的最小二乘斜率；相邻高度点间隔一个 5 ms 控制拍。
 * 输出：高度与垂速均以 65536 表示 1，即分别为 1 m 和 1 m/s；垂速向上为正。
 * 有效：拟合窗口填满、最近真实气压样本未超过允许采样间隔时
 *       GetControl 返回 1。正常 64 Hz 采样周期约 15.6 ms，允许两倍
 *       周期用于调度抖动；超过后停止用旧高度推进 5 ms 拟合网格，
 *       状态标记为陈旧，避免拟合出错误的 0 m/s。
 *       最终超过 2.5 s 无新样本时清空高度和拟合窗口。
 */
void BaroVerticalEstimate_Init(void);
/* 收到新的 HB：sample_tick 为 24 MHz 系统 tick，hb_q16 为高度
 * （65536 表示 1 m，向上为正），hb_flags 为 BaroHb 状态位。
 * 重复的 seq 或 tick 会被忽略。 */
void BaroVerticalEstimate_OnSample(u32 sample_tick, u32 seq, s32 hb_q16,
								   u8 hb_flags);

/* 每个 200 Hz 控制拍调用一次，now 为 24 MHz 系统 tick；
 * 新样本首次参与本拍；无新样本时只在允许的气压采样间隔内沿用
 * 最近 HB 做插拍，超过后停止推进并标记陈旧。 */
void BaroVerticalEstimate_Step(u32 now);

/* 当前控制拍读取同拍结果：h_q16 为高度（65536 表示 1 m），
 * vz_q16 为垂速（65536 表示 1 m/s，向上为正），sample_tick 为所用
 * 气压样本的 24 MHz 时间戳。返回 1 表示窗口已满且压力未过期。 */
u8 BaroVerticalEstimate_GetControl(u32 now, s32 *h_q16, s32 *vz_q16,
								   u32 *sample_tick);

#ifdef FLIGHT_HOST_TEST
s32 BaroVerticalEstimate_GetHeightAlphaQ16(void);
#endif

#endif /* BARO_VERTICAL_ESTIMATE_H */
