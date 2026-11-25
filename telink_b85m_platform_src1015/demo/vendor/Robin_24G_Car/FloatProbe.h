#ifndef FLOAT_PROBE_H
#define FLOAT_PROBE_H

#include "types.h"

// 运行时 float 与 RAM 计时结果；通过 BDT 直接读取本结构。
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

	u32 probe_count;
	u32 probe_sum_ticks;
	u32 probe_max_ticks;
	u32 ctrl_max_ticks;
	u32 remain_min_ticks;
	u32 missed_ticks;
	u32 ctrl_start;

	u32 fixed_mask;
	u32 fixed_pass;
	float fixed_expected[8];
	float fixed_actual[8];
	s32 fixed_int_expected;
	s32 fixed_int_actual;
	u32 mul64_hi_actual;
	u32 mul64_lo_actual;
	u32 mul64_hi_expected;
	u32 mul64_lo_expected;
	u32 mul64_pass;
	u32 ctrl_late_max_ticks;
	u32 ctrl_late_sum_ticks;
	u32 ctrl_count;
	u32 missed_start;
	u32 new_missed_ticks;
	u32 bypass_count;
	u32 bypass_sum_ticks;
	u32 bypass_max_ticks;
	float bypass_acc_mps2[3];
	float bypass_gyro_rad_s[3];
	float bypass_lpf_mps2[3];
	float bypass_dt_s;
	u32 bypass_cal_sum_ticks;
	u32 bypass_cal_max_ticks;
	u32 bypass_lpf_sum_ticks;
	u32 bypass_lpf_max_ticks;
	u32 replace_count;
	u32 replace_sum_ticks;
	u32 replace_max_ticks;
	float replace_acc_mps2[3];
	float replace_gyro_rad_s[3];
	float replace_lpf_mps2[3];
	float replace_dt_s;
	s32 replace_acc_mg[3];
	s32 replace_gyro_q10[3];
	u32 replace_acc_cal_sum_ticks;
	u32 replace_acc_cal_max_ticks;
	u32 replace_gyro_cal_sum_ticks;
	u32 replace_gyro_cal_max_ticks;
	u32 replace_alpha_sum_ticks;
	u32 replace_alpha_max_ticks;
	u32 replace_lpf_sum_ticks;
	u32 replace_lpf_max_ticks;
	u32 replace_conv_sum_ticks;
	u32 replace_conv_max_ticks;
	u32 fixed_mul_ticks;
	u32 fixed_div_ticks;
	u32 bench_mul_count;
	u32 bench_mul_sum_ticks;
	u32 bench_mul_max_ticks;
	u32 bench_div_count;
	u32 bench_div_sum_ticks;
	u32 bench_div_max_ticks;
	u32 bench_i2f_count;
	u32 bench_i2f_sum_ticks;
	u32 bench_i2f_max_ticks;
	u32 bench_f2i_count;
	u32 bench_f2i_sum_ticks;
	u32 bench_f2i_max_ticks;
	u32 div_current_count;
	u32 div_current_sum_ticks;
	u32 div_current_max_ticks;
	u32 div_recip_count;
	u32 div_recip_sum_ticks;
	u32 div_recip_max_ticks;
	u32 full_count;
	u32 full_imu_ticks;
	u32 full_att_ticks;
	u32 full_ctrl_ticks;
	u32 full_mix_ticks;
	u32 full_total_ticks;
	u32 full_max_ticks;
	float full_q[4];
	float full_pwm[4];
} FloatProbeResult;

extern volatile FloatProbeResult g_float_probe;

void FloatProbe_Init(void);
void FloatProbe_Run(const int in[4], u32 tick, s32 acc_mg, s32 gyro_q10);
void FloatProbe_CtrlBegin(u32 now, u32 planned, u16 missed_ticks);
void FloatProbe_CtrlEnd(u32 next_tick, u16 missed_ticks);

#endif /* FLOAT_PROBE_H */
