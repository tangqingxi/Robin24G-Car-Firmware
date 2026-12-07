#ifndef BARO_BHL_DIAG_H
#define BARO_BHL_DIAG_H

#include <types.h>

/*
 * 64 Hz 气压低通 UART 诊断（C_BARO64_BHL_DIAG）。
 *
 * 复用 Baro64Est 的零点和 HB 换算；每个新压力样本把未滤波 HB 同时送入
 * 5/10/20 Hz 三个并联一阶低通。诊断输出只走 BHL UART 帧，不接控制。
 * 内部高度 Q16 米；打包时转整 cm（不是 mm）。
 *
 * 数字一阶低通在标称 fs=64 Hz 下的 -3 dB 系数放在
 * FlightTuning.h 的“64 Hz BHL 气压低通诊断”区：
 *   C_BARO64_BHL_ALPHA5_Q16 / ALPHA10 / ALPHA20。
 * 默认 25036/39182/51118；20 Hz 接近奈奎斯特，按数字域预计算。
 */
void BaroBhlDiag_Init(void);
void BaroBhlDiag_OnSample(u32 sample_tick, u32 seq, s32 pressure_01pa,
						  s32 hb_q16, u8 est_flags);

/* 主机测试读取当前内部 Q16 结果；不参与固件控制。 */
void BaroBhlDiag_GetQ16(s32 *hb_q16, s32 *h5_q16, s32 *h10_q16,
						s32 *h20_q16);
u32 BaroBhlDiag_GetTxDrop(void);

#endif /* BARO_BHL_DIAG_H */
