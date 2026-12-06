//********************************************************************
/*
 * BaroCompUart.h
 *
 * 高度估计实验的原始气压 / 定点温补压力逐样本对照串口诊断。
 *
 * 压力通道维持 4 Hz、8 倍过采样，温度通道 1 Hz、1 倍过采样；
 * 每个新压力样本使用最近一次有效原始温度和出厂校准系数运行现有定点温补。
 * 只做观测，不进入飞控、遥控、姿态或高度估计链路，电机保持停转。
 */
//********************************************************************
#ifndef VENDOR_ROBIN_24G_CAR_BAROCOMPUART_H_
#define VENDOR_ROBIN_24G_CAR_BAROCOMPUART_H_

#include "types.h"

// 复位采集状态；下一次 BaroCompUart_Process() 会重新配置传感器。
void BaroCompUart_Init(void);

// 主循环调用：检查压力/温度就绪位，成功读到新压力样本后发送一行 BC1。
// 温补不可用时原始压力照常发送，温补字段留空。
void BaroCompUart_Process(void);

#endif /* VENDOR_ROBIN_24G_CAR_BAROCOMPUART_H_ */
