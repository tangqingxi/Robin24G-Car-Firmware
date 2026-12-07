#ifndef BARO_BHL_DIAG_H
#define BARO_BHL_DIAG_H

#include <types.h>

/*
 * 气压低通 UART 诊断：64 Hz 版（C_BARO64_BHL_DIAG）在压力样本上滤波；
 * 200 Hz 版（C_BARO64_BHL200_DIAG）在 200 Hz 循环里每 5 ms 推进。
 *
 * 复用 Baro64Est 的零点和 HB 换算；每个新压力样本把未滤波 HB 同时送入
 * 5/10/20 Hz 三个并联一阶低通。200 Hz 版三路高度都更新，但只选
 * C_BARO64_BHL200_VZ_HEIGHT_CH 指定的一路做差分和单份垂速低通。
 * 诊断输出只走 BHL UART 帧，不接控制。内部高度/垂速 Q16 米、米/秒；
 * 打包时高度转整 cm，垂速转整 cm/s。
 *
 * 数字一阶低通在标称 fs=64 Hz 下的 -3 dB 系数放在
 * FlightTuning.h 的“64 Hz BHL 气压低通诊断”区：
 *   C_BARO64_BHL_ALPHA5_Q16 / ALPHA10 / ALPHA20。
 * 默认 25036/39182/51118；20 Hz 接近奈奎斯特，按数字域预计算。
 */
void BaroBhlDiag_Init(void);
void BaroBhlDiag_OnSample(u32 sample_tick, u32 seq, s32 pressure_01pa,
						  s32 hb_q16, u8 est_flags);

/* C_BARO64_BHL200_DIAG：每个 200 Hz 控制拍调用一次；用最近 HB 推进
 * 5/10/20 Hz 三路滤波，并在新样本首次参与后发送该样本的 BHL 帧。
 * C_BARO64_BHL_DIAG（64 Hz 版）中此函数为空操作。 */
void BaroBhlDiag_Step(u32 now);

/* 主机测试读取当前内部 Q16 结果；不参与固件控制。 */
void BaroBhlDiag_GetQ16(s32 *hb_q16, s32 *h5_q16, s32 *h10_q16,
						s32 *h20_q16);
/* 200 Hz 版当前唯一垂速及选中的高度通道；64 Hz 版返回 0。 */
void BaroBhlDiag_GetVzQ16(s32 *vz_q16, u8 *channel);
u32 BaroBhlDiag_GetTxDrop(void);

#endif /* BARO_BHL_DIAG_H */
