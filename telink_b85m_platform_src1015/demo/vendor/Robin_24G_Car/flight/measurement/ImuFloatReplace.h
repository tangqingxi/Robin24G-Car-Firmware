#ifndef IMU_FLOAT_REPLACE_H
#define IMU_FLOAT_REPLACE_H

#include "ImuMeasure.h"

// 用同一次原始六轴读数做 float 校准/低通，并在返回前转回 mg 和 Q10。
void ImuFloatReplace_Init(void);
void ImuFloatReplace_Run(ImuSample *sample);

#endif
