/*
 * FlightTuning.h
 *
 * 机载飞控基线的手动调参入口。
 *
 * 当前 feat/next 只保留采样、姿态估计和垂向估计参数；闭环控制器已删除。
 *   64 Hz / OSR8 温补压力 → 气压零点与 HB → 200 Hz 控制拍更新 5 Hz
 *   高度低通 → 最近 130 个滤后高度点的最小二乘垂速。
 *
 * 单位约定：内部 Q16 SI（m、m/s、m/s²），向上为正。
 * 定点换算：实际量 = 整数 / 2^小数位数。Q16 除以 65536，Q15 除以 32768，
 * Q10 除以 1024，Q8 除以 256。带 MS 或 US 后缀的时间直接填毫秒或微秒。
 */
#ifndef FLIGHT_TUNING_H
#define FLIGHT_TUNING_H

/* ------------------------------------------------------------------------- */
/* 采样与姿态                                                                */
/* ------------------------------------------------------------------------- */

/* 飞控主循环 / IMU 调度频率，Hz。200 Hz 是运行频率，不是版本开关。
 * 200 Hz 对应 5 ms 控制周期；调度预算按 5 ms 核算。 */
#define C_IMU_SAMPLE_HZ                 200
#define FLIGHT_LOOP_HZ                  C_IMU_SAMPLE_HZ

/* 台架姿态文本读取率，Hz；飞控构建由 FLIGHT_LOOP_HZ 调度。
 * 400 Hz 对应 2500 µs。 */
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

/* Mahony 比例增益 Q15；0.5 = 16384（正式基线）。 */
#define C_MAHONY_KP_Q15                 16384

/* 姿态估计 Kp 在线对比固件：固定三组 Q15 增益 2.0/6.0/10.0。
 * 2.0=65536、6.0=196608、10.0=327680，都超过 s16/Q15 的 32768；
 * Euler_UpdateKp 用分段的 32 位无符号乘法和对称舍入，支持到 10.0。 */
#define FLIGHT_ATT_KP_BENCH_0_Q15       65536
#define FLIGHT_ATT_KP_BENCH_1_Q15       196608
#define FLIGHT_ATT_KP_BENCH_2_Q15       327680

/* 加速度模长信任区间，1000 mg = 1 g。850–1150 mg 全信任。 */
#define C_ATT_TRUST_MIN_MG              700
#define C_ATT_TRUST_FULL_LO_MG          850
#define C_ATT_TRUST_FULL_HI_MG          1150
#define C_ATT_TRUST_MAX_MG              1300

/* 启动静置判定：连续 500 ms，角速度和相邻样本变化受限。
 * 102 Q10 ≈ 0.0996 rad/s ≈ 5.7°/s。 */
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
/* 遥控与安全                                                                */
/* ------------------------------------------------------------------------- */

/* 遥控超时：200 ms = 40 个 200 Hz 控制拍；失联 500 ms = 100 拍。 */
#define FLIGHT_CMD_TIMEOUT_MS           200
#define FLIGHT_LINK_TIMEOUT_MS          500

/* ------------------------------------------------------------------------- */
/* 手动给定（ManualSetpoint）                                                */
/* ------------------------------------------------------------------------- */
/* 日常只改本区块，直接填写物理单位；构建工具会换算成定点常量。
 * 杆量满量程沿用 RcInput/MotorMixer 的 MOTOR_STICK_MAX=307，不在此重复。
 * 右滚、前推、右偏航、上推油门为正；Q15 的 32768 留在实现内部。 */

/* 两种模式共用的最大倾角，单位度；初值 30.0f。
 * Stabilized 直接使用；Altitude 的水平加速度上限 g×tan(该值) 由构建
 * 工具从这唯一参数派生。允许 0°<倾角≤45°，避免 tan 奇异和定点溢出。 */
#ifndef FLIGHT_MAX_TILT_DEG
#define FLIGHT_MAX_TILT_DEG             30.0f
#endif

/* 两种模式共用：偏航满杆角速度，单位 rad/s；初值 3.0f。 */
#define FLIGHT_YAW_RATE_MAX_RAD_S       3.0f

/* Altitude：油门中位死区，整数原始解码杆量计数。 */
#define FLIGHT_ALT_STICK_DEADBAND       30
/* Altitude：离中满杆目标垂速，单位 m/s，均填正的速度上限。 */
#define FLIGHT_ALT_VZ_UP_MPS            0.50f
#define FLIGHT_ALT_VZ_DOWN_MPS          0.25f
/* Altitude 垂向 P–PID 初值（物理单位，构建期转 Q16）：
 *   高度 P 0.15f 1/s；垂速 P 3.0f 1/s；
 *   垂速 I 0.0f 1/s²；垂速 D 0.0f 无量纲。
 * I/D 默认关闭；设为非零后实际接入控制器。 */
#define FLIGHT_ALT_POS_P                0.15f
#define FLIGHT_ALT_VZ_P                 3.0f
#define FLIGHT_ALT_VZ_I                 0.0f
#define FLIGHT_ALT_VZ_D                 0.0f

/* ------------------------------------------------------------------------- */
/* 垂向估计                                                                  */
/* ------------------------------------------------------------------------- */

/* 估计器：高度低通截止频率，Hz。构建时自动换算成 Q16 数字 -3 dB 系数，
 * 写入 flight/estimation/BaroVerticalAlpha.h；逐拍只读整数。
 * 当前 5 Hz 对应 Q16 9509（改 Hz 后由生成器自动更新）。 */
#ifndef C_VERTICAL_HEIGHT_FC_HZ
#define C_VERTICAL_HEIGHT_FC_HZ         (5.0f)
#endif
/* 垂速拟合点数：最近 N 个 200 Hz 控制拍的滤后高度点。窗口填满且压力
 * 未过期才输出有效高度/垂速估计。130 点 = 130×5 ms = 650 ms。 */
#ifndef C_VERTICAL_VZ_WINDOW_POINTS
#define C_VERTICAL_VZ_WINDOW_POINTS     130u
#endif

/* 调参速查：控制周期 200 Hz → 5 ms；高度低通 5 Hz → Q16 9509；
 * 垂速窗口 130 点 × 5 ms = 650 ms。 */

#endif /* FLIGHT_TUNING_H */
