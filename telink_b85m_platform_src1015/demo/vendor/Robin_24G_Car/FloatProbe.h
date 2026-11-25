#ifndef FLOAT_PROBE_H
#define FLOAT_PROBE_H

#include "types.h"

// 运行时 float 运算诊断结果；通过 BDT 直接读取本结构。
typedef struct __attribute__((aligned(4))) {
	u32 magic;
	u32 seq;
	float add;
	float sub;
	float mul;
	float div;
	float cmp_lt;
	float cmp_eq;
	float int_to_float;
	s32 float_to_int;
	float sqrt_in;
	float sqrt_out;
	float acc_x_mps2;
	float gyro_x_rad_s;
	float dt_s;
} FloatProbeResult;

extern volatile FloatProbeResult g_float_probe;

void FloatProbe_Init(void);
void FloatProbe_Run(const int in[4], u32 tick, s32 acc_mg, s32 gyro_q10);

#endif /* FLOAT_PROBE_H */
