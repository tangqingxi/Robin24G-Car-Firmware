#ifndef IMU_FLOAT_BYPASS_H
#define IMU_FLOAT_BYPASS_H

#include "ImuMeasure.h"

// 仅用于耗时对照的 float 三轴校准和低通状态；不进入姿态估计。
void ImuFloatBypass_Init(void);
void ImuFloatBypass_Run(const ImuSample *sample);

#endif
