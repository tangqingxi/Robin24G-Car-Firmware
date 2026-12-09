/*
 * ManualSetpointTuning.h
 *
 * 由 tools/gen_manual_setpoint.py 从 FlightTuning.h 和 model.h 自动生成，
 * 不要手工修改。所有值均为整数定点，正式 TC32 逐拍路径只读这些常量。
 *
 * 源参数：
 *   最大倾角 30 度
 *   满杆偏航角速度 3 rad/s
 *   上升/下降垂速 0.5/0.25 m/s
 *   锁高垂速阈值 0.05 m/s
 *   重力 9.80698 m/s²
 */
#ifndef MANUAL_SETPOINT_TUNING_H
#define MANUAL_SETPOINT_TUNING_H

/* 允许主机回归用 -D 覆盖以验证边界；正式构建由生成器写入。 */
#ifndef MS_TILT_DEG100
#define MS_TILT_DEG100                  3000
#endif
#ifndef MS_YAW_RATE_Q10
#define MS_YAW_RATE_Q10                 3072
#endif
#ifndef MS_ALT_VZ_UP_Q16
#define MS_ALT_VZ_UP_Q16                32768
#endif
#ifndef MS_ALT_VZ_DOWN_Q16
#define MS_ALT_VZ_DOWN_Q16              16384
#endif
#ifndef MS_ALT_LOCK_VZ_Q16
#define MS_ALT_LOCK_VZ_Q16              3277
#endif
#ifndef MS_ALT_ACC_Q10
#define MS_ALT_ACC_Q10                  5798
#endif

/* 生成后的整数范围检查；这里不使用浮点宏做 #if 比较。 */
#if MS_TILT_DEG100 <= 0 || MS_TILT_DEG100 > 4500
#error "MS_TILT_DEG100 必须在 (0, 4500]"
#endif
#if MS_ALT_VZ_UP_Q16 <= 0 || MS_ALT_VZ_DOWN_Q16 <= 0
#error "定高升降速度必须为正"
#endif
#if MS_ALT_LOCK_VZ_Q16 <= 0
#error "锁高垂速阈值必须为正"
#endif
#if MS_ALT_ACC_Q10 <= 0
#error "Altitude 水平加速度上限必须为正"
#endif

#endif /* MANUAL_SETPOINT_TUNING_H */
