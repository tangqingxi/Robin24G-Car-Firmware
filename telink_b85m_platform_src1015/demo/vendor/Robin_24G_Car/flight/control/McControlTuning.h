/*
 * McControlTuning.h
 *
 * 由 tools/gen_mc_control.py 从 FlightTuning.h 自动生成。
 * 正式逐拍路径只读整数，不执行浮点。
 *
 * 整数与物理值换算：增益整数除以 65536 得到物理值。
 * 例如当前姿态滚转 P 262144/65536 = 4 s⁻¹；
 * D 整数 6554/65536 ≈ 0.1（无量纲）。
 *
 * 姿态 P 单位 s⁻¹：
 *   滚转 / 俯仰 / 偏航 = 4 / 5 / 3
 * 角速度 P 单位 s⁻¹：
 *   滚转 / 俯仰 / 偏航 = 28 / 17 / 18.5
 * 角速度 I 单位 s⁻²：
 *   滚转 / 俯仰 / 偏航 = 3 / 8.5 / 0
 * 角速度 D 无量纲：
 *   滚转 / 俯仰 / 偏航 = 0 / 0 / 0
 */
#ifndef MC_CONTROL_TUNING_H
#define MC_CONTROL_TUNING_H

/* 姿态 P，单位 s⁻¹。 */
#ifndef MC_ATT_KP_ROLL_Q16
#define MC_ATT_KP_ROLL_Q16              262144
#endif
#ifndef MC_ATT_KP_PITCH_Q16
#define MC_ATT_KP_PITCH_Q16             327680
#endif
#ifndef MC_ATT_KP_YAW_Q16
#define MC_ATT_KP_YAW_Q16               196608
#endif

/* 角速度 P，单位 s⁻¹。 */
#ifndef MC_RATE_KP_ROLL_Q16
#define MC_RATE_KP_ROLL_Q16             1835008
#endif
#ifndef MC_RATE_KP_PITCH_Q16
#define MC_RATE_KP_PITCH_Q16            1114112
#endif
#ifndef MC_RATE_KP_YAW_Q16
#define MC_RATE_KP_YAW_Q16              1212416
#endif

/* 角速度 I，单位 s⁻²。 */
#ifndef MC_RATE_KI_ROLL_Q16
#define MC_RATE_KI_ROLL_Q16             196608
#endif
#ifndef MC_RATE_KI_PITCH_Q16
#define MC_RATE_KI_PITCH_Q16            557056
#endif
#ifndef MC_RATE_KI_YAW_Q16
#define MC_RATE_KI_YAW_Q16              0
#endif

/* 角速度 D，无量纲。 */
#ifndef MC_RATE_KD_ROLL_Q16
#define MC_RATE_KD_ROLL_Q16             0
#endif
#ifndef MC_RATE_KD_PITCH_Q16
#define MC_RATE_KD_PITCH_Q16            0
#endif
#ifndef MC_RATE_KD_YAW_Q16
#define MC_RATE_KD_YAW_Q16              0
#endif

#endif /* MC_CONTROL_TUNING_H */
