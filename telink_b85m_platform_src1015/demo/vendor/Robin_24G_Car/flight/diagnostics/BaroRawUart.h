//********************************************************************
/*
 * BaroRawUart.h
 *
 * LPC2623 原始压力串口台架诊断（独立构建模式，默认关闭）。
 *
 * 只把压力通道设置成 4 Hz、8 倍过采样，然后按 4 Hz 读取原始压力码；
 * 不加载校准系数，不计算温度补偿、气压零点、姿态或高度。
 * 采样和发送都在主循环里完成，电机保持停转，不依赖遥控器、解锁或姿态初始化。
 */
//********************************************************************
#ifndef VENDOR_ROBIN_24G_CAR_BARORAWUART_H_
#define VENDOR_ROBIN_24G_CAR_BARORAWUART_H_

#include "types.h"

// 复位采集状态；下一次 BaroRawUart_Process() 会重新配置传感器。
void BaroRawUart_Init(void);

// 主循环调用：到点检查数据就绪，成功读到新样本后发送一行 BR1 文本。
// 未就绪或读取失败只跳过，不补零、不重发上一条样本。
void BaroRawUart_Process(void);

#endif /* VENDOR_ROBIN_24G_CAR_BARORAWUART_H_ */
