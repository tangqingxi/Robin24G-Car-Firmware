/*
 * FlightTuning.h
 *
 * 机载飞控基线的手动调参入口。
 *
 * 当前唯一垂向链路：
 *   64 Hz / OSR8 温补压力 → 气压零点与 HB → 200 Hz 控制拍更新 5 Hz
 *   高度低通 → 最近 130 个滤后高度点的最小二乘垂速。
 * 垂向估计参数和垂向控制参数集中在下方“垂向估计与控制”区块。
 *
 * 单位约定：内部 Q16 SI（m、m/s、m/s²），向上为正；控制器内部转 NED。
 * 定点换算：实际量 = 整数 / 2^小数位数。Q16 除以 65536，Q15 除以 32768，
 * Q10 除以 1024，Q8 除以 256。带 MS 或 US 后缀的时间直接填毫秒或微秒。
 */
#ifndef FLIGHT_TUNING_H
#define FLIGHT_TUNING_H

/* ------------------------------------------------------------------------- */
/* 采样与姿态                                                                */
/* ------------------------------------------------------------------------- */

/* 飞控主循环 / IMU 调度频率，Hz。200 Hz 是运行频率，不是版本开关。 */
#define C_IMU_SAMPLE_HZ                 200
#define FLIGHT_LOOP_HZ                  C_IMU_SAMPLE_HZ

/* 台架姿态文本读取率，Hz；飞控构建由 FLIGHT_LOOP_HZ 调度。 */
#define C_ATT_SAMPLE_HZ                 400
#define C_ATT_SAMPLE_US                 (1000000 / C_ATT_SAMPLE_HZ)

/* 台架姿态文本和统计文本频率，Hz。 */
#define C_ATT_TX_HZ                     14
#define C_ATT_STAT_HZ                   1

/* 传感器灵敏度：加速度为 2048 LSB/g，陀螺为 16.4 LSB/(°/s)。 */
#define C_ACC_LSB_PER_G                 2048
#define C_GYRO_LSB_PER_DPS_X10          164

/* 陀螺片内 UI 低通档位：3 = ODR/16，标称 50 Hz。 */
#define C_GYRO_LPF_SEL                  3
#define C_GYRO_LPF_HZ_NOMINAL           50

/* 加速度一阶低通：1=启用，0=旁路。5305 µs 对应名义截止约 30 Hz。 */
#define C_ACC_LPF_EN                    1
#define C_ACC_LPF_TAU_US                5305

/* ------------------------------------------------------------------------- */
/* 气压采样与零点                                                            */
/* ------------------------------------------------------------------------- */

/* 温补压力默认 64 Hz / OSR8，温度 1 Hz / OSR1。IDE 和独立构建显式
 * 传入同样的值；这里保留默认值，便于主机回归直接编译。 */
#ifndef C_BARO_SAMPLE_HZ
#define C_BARO_SAMPLE_HZ                64
#endif
#ifndef C_BARO_OSR
#define C_BARO_OSR                      8
#endif
#ifndef C_BARO_TEMP_SAMPLE_HZ
#define C_BARO_TEMP_SAMPLE_HZ           1
#endif
#ifndef C_BARO_TEMP_OSR
#define C_BARO_TEMP_OSR                 1
#endif
#if C_BARO_OSR == 8 && C_BARO_SAMPLE_HZ > 64
#error "C_BARO_SAMPLE_HZ 超过 8 倍过采样下的转换时间预算（最大 64 Hz）"
#endif

/* 开机静置零点：至少 8 s 且至少 32 个有效样本。 */
#define C_BARO_ZERO_MS                  8000
#define C_BARO_MIN_ZERO_SAMPLES         32u

/* B6 遥测周期，ms。B6 只回传温补压力、HB、时间戳和四路 PWM。 */
#define C_BARO_TELEM_MS                 100

/* 飞控温补温度源：0=最新有效温度，1=最近 3 次有效温度平均。 */
#define C_BARO_TEMP_AVG3                0

/* 飞控气压服务：启动等待、压力有效期、单步剩余预算、未就绪重试。 */
#define C_BARO_START_MS                 5000
#define C_BARO_MAX_AGE_MS               2500
#define C_BARO_STEP_BUDGET_US           1000
#define C_BARO_RETRY_MS                 2
#define C_BARO_RETRY_MAX                3u

/* ------------------------------------------------------------------------- */
/* 姿态与校准                                                                */
/* ------------------------------------------------------------------------- */

/* Mahony 比例增益 Q15；0.5 = 16384。 */
#define C_MAHONY_KP_Q15                 16384

/* 加速度模长信任区间，1000 mg = 1 g。850–1150 mg 全信任。 */
#define C_ATT_TRUST_MIN_MG              700
#define C_ATT_TRUST_FULL_LO_MG          850
#define C_ATT_TRUST_FULL_HI_MG          1150
#define C_ATT_TRUST_MAX_MG              1300

/* 启动静置判定：连续 500 ms，角速度和相邻样本变化受限。 */
#define C_ATT_INIT_STILL_US             500000
#define C_ATT_INIT_GYRO_MAX_Q10         102
#define C_ATT_INIT_ACC_DEV_MG           60
#define C_ATT_INIT_ACC_LO_MG            700
#define C_ATT_INIT_ACC_HI_MG            1300

/* 相邻有效 IMU 样本超过 100 ms 时重建积分端点。 */
#define C_ATT_MAX_GAP_100US             1000

/* 单次更新保护：50 ms / 1 rad。 */
#define C_ATT_MAX_UPDATE_DT_100US       500
#define C_ATT_MAX_STEP_Q10              1024

/* ------------------------------------------------------------------------- */
/* 遥控与姿态控制                                                            */
/* ------------------------------------------------------------------------- */

#define FLIGHT_CMD_TIMEOUT_MS           200
#define FLIGHT_LINK_TIMEOUT_MS          500

/* 杆量上限、最大倾角（0.01°）、最大 yaw 角速度（Q10 rad/s）。 */
#define FLIGHT_STICK_MAX                307
#define FLIGHT_MAX_TILT_DEG100          3000
#define FLIGHT_YAW_RATE_MAX_Q10         3072

/* 姿态外环 P 为 1500/256≈5.86。角速度上限为 4096/1024=4 rad/s。
 * roll 与 pitch 内环 P 为 0.25，yaw 内环 P 为 2.0。 */
#define FLIGHT_ATT_KP_Q8                1500
#define FLIGHT_RATE_LIMIT_Q10           4096
#define FLIGHT_KP_Q8                    64
#define FLIGHT_YAW_KP_Q8                512

/* 角速度内环 I/D 与积分/纠偏限幅。 */
#define FLIGHT_KI_Q16                   0
#define FLIGHT_KD_Q8                    0
#define FLIGHT_RATE_INT_MAX             1000000
#define FLIGHT_CORR_LIMIT_Q10           4096

/* ------------------------------------------------------------------------- */
/* 角加速度环与目标力矩接口（第一版纯 P，尚未进入混控）                      */
/* ------------------------------------------------------------------------- */
/* 角速度误差 eω = ω目标 − ω实测，单位 rad/s（沿用 Q10）。
 * 目标角加速度 α = Kp·eω，Kp 单位 1/s；第一版只保留 P，I/D 暂不启用。
 * α 用 Q16 rad/s²，即 1 LSB = 1/65536 rad/s²。
 * 下面三个 Kp 是独立的新增益，不替换上面原 RateControl 的
 * FLIGHT_KP_Q8 / FLIGHT_YAW_KP_Q8；原 PWM 纠偏路径仍使用旧增益。
 * 第一版数值为接口占位，尚未按实机角加速度响应标定。 */
#ifndef FLIGHT_ALPHA_KP_ROLL_Q16
#define FLIGHT_ALPHA_KP_ROLL_Q16        (4 * 65536)   /* 4 1/s */
#endif
#ifndef FLIGHT_ALPHA_KP_PITCH_Q16
#define FLIGHT_ALPHA_KP_PITCH_Q16       (4 * 65536)   /* 4 1/s */
#endif
#ifndef FLIGHT_ALPHA_KP_YAW_Q16
#define FLIGHT_ALPHA_KP_YAW_Q16         (2 * 65536)   /* 2 1/s */
#endif

/* 角加速度域限幅，单位 rad/s²；Q16。第一版取 ±32 rad/s²，
 * 与原角速度限幅 ±4 rad/s 相互独立。 */
#ifndef FLIGHT_ALPHA_LIMIT_Q16
#define FLIGHT_ALPHA_LIMIT_Q16          (32 * 65536)  /* ±32 rad/s² */
#endif

/* 三轴惯量、质量和力臂统一放在 flight/model.h，本文件不再重复定义。
 * 第一版按主轴解耦：τ = diag(Ixx, Iyy, Izz) · α，只实现 τ = J·α。
 * 惯量为模型估算值，未标定；第一版只提供 τ 接口，不把 τ 分配成电机 PWM。 */

/* ------------------------------------------------------------------------- */
/* 垂向估计与控制（唯一飞控链路）                                            */
/* ------------------------------------------------------------------------- */

/* 估计器：高度低通截止频率，Hz。构建时自动换算成 Q16 数字 -3 dB 系数，
 * 写入 flight/estimation/BaroVerticalAlpha.h；逐拍只读整数。 */
#ifndef C_VERTICAL_HEIGHT_FC_HZ
#define C_VERTICAL_HEIGHT_FC_HZ         (5.0f)
#endif
/* 垂速拟合点数：最近 N 个 200 Hz 控制拍的滤后高度点。窗口填满且压力
 * 未过期才允许垂向控制接管。 */
#ifndef C_VERTICAL_VZ_WINDOW_POINTS
#define C_VERTICAL_VZ_WINDOW_POINTS     130u
#endif

/* 离中杆量控垂速：死区边缘为 0，满杆为目标值。
 * 这两个上限只用于离中分支；中位位置环输出不受它们约束。 */
#define C_VERTICAL_STICK_VZ_UP_MM_S     500
#define C_VERTICAL_STICK_VZ_DOWN_MM_S   250
/* 油门中位死区，杆量单位（0..307 的绝对值）。 */
#define C_VERTICAL_STICK_CENTER_DEADBAND 30

/* 中位定高：位置 P = 0.15 s⁻¹（Q16 9830）。目标垂速 = P × 高度误差，
 * 直接送入共用垂速环，不做升降速度前置裁剪或后置限幅。 */
#define C_VERTICAL_HEIGHT_P_Q16         9830

/* 共用垂速 PI：P=3 s⁻¹；每拍积分增量 = 误差 × NUM / DIV，
 * 连续时间 I = NUM × 控制频率 / DIV = 1×200/2000 = 0.10 s⁻²。 */
#ifndef C_VERTICAL_VZ_P
#define C_VERTICAL_VZ_P                 3
#endif
#define C_VERTICAL_VZ_I_NUM             1
#define C_VERTICAL_VZ_I_DIV             (10 * FLIGHT_LOOP_HZ)
/* 积分状态限幅约 4g；最终加速度指令仍夹到 2g。 */
#define C_VERTICAL_I_LIMIT_Q16          2571632
#define C_VERTICAL_ACC_LIMIT_Q16        1285816
/* Q16 加速度换 PWM 的分母，约 2×9.81×65536。 */
#define C_VERTICAL_PWM_SCALE            1285816

/* 修正/交回/输出：修正变化率 1/拍；交回 4/拍；内部总油门限幅 ±1000。 */
#define C_VERTICAL_TRIM_STEP            1
#define C_VERTICAL_RETURN_STEP          4
#define C_VERTICAL_OUT_LIMIT            1000
/* K6 遥测周期，ms。 */
#define C_VERTICAL_TELEM_MS             200

#endif /* FLIGHT_TUNING_H */
