//********************************************************************
/*
 * HeightEstUart.h
 *
 * LPC2623 高度估计台架诊断（C_HEIGHT_EST_UART_DIAG=1 时参与编译）。
 *
 * 200 Hz 运行姿态、垂直加速度和两级互补滤波；压力 4 Hz、温度 1 Hz。
 * 输出两条气压高度、融合高度和融合垂速，不进入飞控、遥控或电机控制。
 */
//********************************************************************
#ifndef VENDOR_ROBIN_24G_CAR_HEIGHTESTUART_H_
#define VENDOR_ROBIN_24G_CAR_HEIGHTESTUART_H_

#include "types.h"

// 复位全部采集/估计状态；下一次 Process 会重新初始化传感器和估计器。
void HeightEstUart_Init(void);

// 主循环调用；内部按 200 Hz 调度估计，遥测频率独立。
void HeightEstUart_Process(void);

#ifdef HEIGHT_EST_UART_HOST_TEST
// 主机回归用：直接格式化各记录，检查字段取极值时的帧长。
u16 HeightEstUart_TestFormatBp(char *buf, u32 tick, u32 seq, s32 raw,
							   u8 have_temp, s32 temp, u32 temp_tick,
							   u8 comp_valid, s32 comp,
							   u8 fixed_valid, s32 fixed_mm,
							   u8 rt_valid, s32 rt_mm, u8 valid);
u16 HeightEstUart_TestFormatBa(char *buf, u32 tick, u32 seq,
							   const s32 q[4], const s16 raw_acc[3], u8 valid);
u16 HeightEstUart_TestFormatBh(char *buf, u32 tick, u32 seq,
							   s32 hb_mm, s32 h_fused_mm, s32 h_out_mm,
							   s32 vz_mm_s, u8 flags);
u16 HeightEstUart_TestFormatBi(char *buf, u32 tick, u32 seq, u32 hb_tick,
							   s32 v_baro_mm_s, s32 b_online,
							   s32 residual_mm, u32 dt_baro_ms, u8 flags);
u16 HeightEstUart_TestFormatBs(char *buf, u32 tick, u32 seq, u32 zero_n,
							   u8 zero_ready, u8 imu_ready, u8 bias_ready,
							   u8 cal_valid, u32 az_n, u32 hb_n, u32 over5,
							   u32 missed, u32 tx_drop);
u16 HeightEstUart_TestFormatBt(char *buf, u32 tick, u32 seq,
							   u32 imu_us, u32 baro_us, u32 fusion_us,
							   u32 uart_us, u32 full_us);
#endif

#endif /* VENDOR_ROBIN_24G_CAR_HEIGHTESTUART_H_ */
