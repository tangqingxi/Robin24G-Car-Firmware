#ifndef FULL_FLOAT_PROTO_H
#define FULL_FLOAT_PROTO_H

#include "ImuMeasure.h"

// 全浮点诊断链：原始 IMU -> 浮点校准/低通 -> 四元数 -> 外环/内环 -> 四路混控。
void FullFloatProto_Init(void);
// 返回 1 表示本拍完整计算链执行完成；电机输出只写诊断，不写真实 PWM。
u8 FullFloatProto_Run(ImuMeasure *imu, const int cmd[4]);
// 诊断状态
u8 FullFloatProto_Ready(void);
const float *FullFloatProto_Quat(void);
const float *FullFloatProto_Pwm(void);

#endif
