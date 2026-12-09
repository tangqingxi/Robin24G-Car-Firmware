/*
 * AltitudeMcPosControlTuning.h
 *
 * 由 tools/gen_altitude_control.py 从 FlightTuning.h 自动生成。
 * 所有增益为 Q16；正式逐拍路径只读整数，不执行浮点。
 *
 * 高度 P 0.15 1/s，垂速 P 3 1/s，
 * 垂速 I 0 1/s²，垂速 D 0（无量纲）。
 */
#ifndef ALTITUDE_MC_POS_CONTROL_TUNING_H
#define ALTITUDE_MC_POS_CONTROL_TUNING_H

/* 允许主机回归用 -D 覆盖；正式构建由生成器写入。 */
#ifndef ALT_KZ_Q16
#define ALT_KZ_Q16                      9830
#endif
#ifndef ALT_KVP_Q16
#define ALT_KVP_Q16                     196608
#endif
#ifndef ALT_KVI_Q16
#define ALT_KVI_Q16                     0
#endif
#ifndef ALT_KVD_Q16
#define ALT_KVD_Q16                     0
#endif

#if ALT_KZ_Q16 < 0 || ALT_KVP_Q16 < 0 || ALT_KVI_Q16 < 0 || ALT_KVD_Q16 < 0
#error "Altitude P–PID Q16 增益不能为负"
#endif

#endif /* ALTITUDE_MC_POS_CONTROL_TUNING_H */
