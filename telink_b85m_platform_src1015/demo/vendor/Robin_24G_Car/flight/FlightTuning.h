/*
 * FlightTuning.h
 *
 * 小飞机手动调参入口。先按用途选整组，调参时以 A 组为台架对照基准。
 *
 * 组号   用途                     气压置零   α       β        Ki (s⁻³)   τ_out (s)
 *   0    日常构建默认组             8 点      0.20    0.010    0.002      5.7
 *   1    高度台架起调基准 A        32 点      0.12    0.003    0.002      3.0
 *   2    高度台架对照 B            32 点      0.30    0.008    0.005      2.5
 *
 * 日常飞控中的 α–β 参数为备用值，实际飞控路径由构建开关选择。
 * 未指定 FLIGHT_TUNING_GROUP 时选 0。高度台架交付的构建命令显式选 1。
 * 三组压力都为 4 Hz、8 倍过采样，温度都为 1 Hz、1 倍过采样。
 *
 * 定点换算：实际量 = 整数 / 2^小数位数。Q16 除以 65536，Q15 除以 32768，
 * Q10 除以 1024，Q8 除以 256。填写新值时，将实际量乘以相应倍数再四舍五入。
 * 例如 Q16 的 7864 约为 0.12，Q16 的 6554 约为 0.10。
 * 带 MS 或 US 后缀的时间直接填毫秒或微秒。构建与诊断开关集中在 FlightConfig.h。
 */
#ifndef FLIGHT_TUNING_H
#define FLIGHT_TUNING_H

#define FLIGHT_TUNING_GROUP_DAILY       0
#define FLIGHT_TUNING_GROUP_HEIGHT_A    1
#define FLIGHT_TUNING_GROUP_HEIGHT_B    2

#ifndef FLIGHT_TUNING_GROUP
#define FLIGHT_TUNING_GROUP             FLIGHT_TUNING_GROUP_DAILY
#endif

#if (FLIGHT_TUNING_GROUP == FLIGHT_TUNING_GROUP_HEIGHT_A)
/* A 组：本机台架起调值，暂沿用 CUAV 98 号参数；后续按本机已知高差升降数据再调。 */
#define FT_BARO_SAMPLE_HZ               4
#define FT_BARO_ALT_ZERO_SAMPLES        32
#define FT_AB_ALPHA_Q16                 7864    /* 0.1200 */
#define FT_AB_BETA_Q16                  197     /* 0.003006 */
#define FT_AB_KI_Q16                    131     /* 0.001999 */
#define FT_AB_OUTPUT_TAU_MS             3000
#elif (FLIGHT_TUNING_GROUP == FLIGHT_TUNING_GROUP_HEIGHT_B)
/* B 组：同频对照，对应 99 号实验参数，修正增益更大，输出跟踪更快。 */
#define FT_BARO_SAMPLE_HZ               4
#define FT_BARO_ALT_ZERO_SAMPLES        32
#define FT_AB_ALPHA_Q16                 19661   /* 0.3000 */
#define FT_AB_BETA_Q16                  524     /* 0.007996 */
#define FT_AB_KI_Q16                    328     /* 0.005005 */
#define FT_AB_OUTPUT_TAU_MS             2500
#elif (FLIGHT_TUNING_GROUP == FLIGHT_TUNING_GROUP_DAILY)
/* 日常默认：传统气压高度用 8 个有效样本置零，下面四项为备用 α–β 参数。 */
#define FT_BARO_SAMPLE_HZ               4
#define FT_BARO_ALT_ZERO_SAMPLES        8
#define FT_AB_ALPHA_Q16                 13107   /* 0.2000，仅备用 */
#define FT_AB_BETA_Q16                  655     /* 0.009995，仅备用 */
#define FT_AB_KI_Q16                    131     /* 0.001999，仅备用 */
#define FT_AB_OUTPUT_TAU_MS             5700
#else
#error "FLIGHT_TUNING_GROUP 必须是 0/1/2"
#endif

/* ------------------------------------------------------------------------- */
/* 采样与预处理                                                              */
/* ------------------------------------------------------------------------- */

/* 飞控主循环 / IMU 调度频率，Hz。 */
#define C_IMU_SAMPLE_HZ                 200
#define FLIGHT_LOOP_HZ                  C_IMU_SAMPLE_HZ

/* 台架姿态文本读取率，Hz；飞控构建由 FLIGHT_LOOP_HZ 调度。 */
#define C_ATT_SAMPLE_HZ                 400
#define C_ATT_SAMPLE_US                 (1000000 / C_ATT_SAMPLE_HZ)

/* 台架姿态文本和统计文本频率，Hz。 */
#define C_ATT_TX_HZ                     14
#define C_ATT_STAT_HZ                   1

/* 传感器灵敏度：加速度为 2048 LSB/g，陀螺为 16.4 LSB/(°/s)，后者乘 10 存成整数 164。 */
#define C_ACC_LSB_PER_G                 2048
#define C_GYRO_LSB_PER_DPS_X10          164

/* 陀螺片内 UI 低通档位：3 = ODR/16，标称 50 Hz。 */
#define C_GYRO_LPF_SEL                  3
#define C_GYRO_LPF_HZ_NOMINAL           50

/* 加速度一阶低通：1=启用，0=旁路。5305 µs 的时间常数对应名义截止约 30 Hz。
 * 姿态重力纠偏和垂直加速度投影共用低通后的三轴值。 */
#define C_ACC_LPF_EN                    1
#define C_ACC_LPF_TAU_US                5305

/* 统一采样：压力 4 Hz、8 倍过采样，温度 1 Hz、1 倍过采样。
 * 压力频率是输出样本节奏，过采样是芯片每次转换的配置。台架和飞控共用默认值。 */
/* 诊断对照档：4/8/16/32/64 Hz。OSR=8 时单次压力转换约 14.8 ms，
 * 再叠加 1 Hz 温度的 3.6 ms/s，64 Hz 已接近上限；128 Hz 不满足时间预算。 */
#ifndef C_BARO_SAMPLE_HZ
#define C_BARO_SAMPLE_HZ                FT_BARO_SAMPLE_HZ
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

/* 64 Hz 纯气压高度/垂速验证参数。高度、垂速均为向上为正，单位 mm、mm/s。
 * 零点仍按开机静置约 8 s 建立，不随采样率缩短。 */
#define C_BARO64_ZERO_MS                8000
/* 纯气压验证版保持原 500 ms 高度低通，回归继续按原参数检查。
 * K3/电机诊断高度改由下方 K3 区域的 C_BARO64_K3_HEIGHT_FC_HZ 换算；
 * 垂速两版共用 C_BARO64_VZ_FC_HZ（默认 0.07957747 Hz → 2000 ms）。 */
#define C_BARO64_HEIGHT_TAU_MS          500

/* ==================== 64 Hz BHL 气压低通诊断 ====================
 * 只用于 C_BARO64_BHL_DIAG；3 个通道名义 5/10/20 Hz。
 * Q16 alpha 按数字一阶低通在标称 fs=64 Hz 的 -3 dB 点预计算：
 *   w = 2π f_c / 64
 *   b = 2 - cos(w) - sqrt((2 - cos(w))^2 - 1)
 *   alpha = 1 - b
 * 20 Hz 接近奈奎斯特，必须用数字域结果，不能套模拟 tau 近似。
 * 改截止频率后按上式重算 Q16，再填下面三个宏；BaroBhlDiag.c 逐样本
 * 只用整数 alpha。可直接运行的换算：
 *   python -c "import math; fs=64; [print(f, round((1-(2-math.cos(w)-math.sqrt((2-math.cos(w))**2-1)))*65536)) for f in (5,10,20) for w in [2*math.pi*f/fs]]"
 */
#ifndef C_BARO64_BHL_ALPHA5_Q16
#define C_BARO64_BHL_ALPHA5_Q16         11650
#endif
#ifndef C_BARO64_BHL_ALPHA10_Q16
#define C_BARO64_BHL_ALPHA10_Q16        16616
#endif
#ifndef C_BARO64_BHL_ALPHA20_Q16
#define C_BARO64_BHL_ALPHA20_Q16        25036
#endif

/* ==================== 200 Hz 高度低通诊断 ====================
 * 只用于 C_BARO64_BHL200_DIAG；压力仍 64 Hz，滤波在 200 Hz 循环里
 * 每 5 ms 用最近 HB 推进一步。三路 5/10/20 Hz 的 Q16 alpha 按同一个
 * 数字一阶低通 -3 dB 定义在 fs=200 Hz 预计算：
 *   w = 2π f_c / 200
 *   b = 2 - cos(w) - sqrt((2 - cos(w))^2 - 1)
 *   alpha = 1 - b
 * 对应关系：
 *   5 Hz  -> 9509  (0.145089)
 *   10 Hz -> 17546 (0.267731)
 *   20 Hz -> 29877 (0.455887)
 * 逐拍只用 Q16 整数。改截止频率后重算：
 *   python -c "import math; fs=200; [print(f, round((1-(2-math.cos(w)-math.sqrt((2-math.cos(w))**2-1)))*65536)) for f in (5,10,20) for w in [2*math.pi*f/fs]]"
 * 离线对比基准沿用当前 K3 高度截止 C_BARO64_K3_HEIGHT_FC_HZ=0.05305165 Hz。
 */
#ifndef C_BARO64_BHL200_ALPHA5_Q16
#define C_BARO64_BHL200_ALPHA5_Q16      9509
#endif
#ifndef C_BARO64_BHL200_ALPHA10_Q16
#define C_BARO64_BHL200_ALPHA10_Q16     17546
#endif
#ifndef C_BARO64_BHL200_ALPHA20_Q16
#define C_BARO64_BHL200_ALPHA20_Q16     29877
#endif
/* 200 Hz 候选的三路垂速低通共用截止频率，单独可调。
 * 默认 0.07957747 Hz ≈ τ=2 s；板端按实际控制拍 dt 用
 * α = dt/(τ+dt) 生成 Q16，跳拍时自动用实际间隔。
 * 首试三档都用该值，方便只比较高度滤波档位的影响。 */
#ifndef C_BARO64_BHL200_VZ_FC_HZ
#define C_BARO64_BHL200_VZ_FC_HZ        (0.07957747f)
#endif
/* 200 Hz 候选只维护一份垂速状态：三路高度都更新，选以下一路做差分。
 * 0=5 Hz，1=10 Hz，2=20 Hz；默认 5 Hz。
 * 离线比较多档垂速时，分别用 0/1/2 各跑一遍，每遍重新初始化垂速滤波。 */
#ifndef C_BARO64_BHL200_VZ_HEIGHT_CH
#define C_BARO64_BHL200_VZ_HEIGHT_CH   0
#endif
#define C_BARO64_TELEM_MS               100
#define C_BARO64_MIN_ZERO_SAMPLES       32u
/* 飞控温补温度源：0=最新有效温度，1=最近 3 次有效温度平均。 */
#define C_BARO_TEMP_AVG3                0
/* 最近一次有效温度的最大允许数据年龄，单位 ms。 */
#define C_BARO_TEMP_MAX_AGE_MS          2500

/* 高度 UART 台架的可选压力低通：0=旁路，1=启用。
 * TAU_MS 是压力低通时间常数，单位 ms。该参数与输出高度跟踪 τ_out 各自独立。 */
#ifndef C_BARO_LPF_EN
#define C_BARO_LPF_EN                   0
#endif
#ifndef C_BARO_LPF_TAU_MS
#define C_BARO_LPF_TAU_MS               250
#endif

/* 飞控气压服务：启动等待、压力有效期、单步所需的控制拍剩余预算、未就绪重试。 */
#define C_BARO_START_MS                 5000    /* 上电后开始查询的等待，ms */
#define C_BARO_MAX_AGE_MS               2500    /* 温补压力的最大数据年龄，ms */
#define C_BARO_STEP_BUDGET_US           1000    /* 距下一控制拍至少保留的时间，µs */
#define C_BARO_RETRY_MS                 2       /* 压力未就绪时的短重试间隔，ms */
#define C_BARO_RETRY_MAX                3u      /* 每个压力采样周期的短重试上限 */

/* ------------------------------------------------------------------------- */
/* 姿态与校准                                                                */
/* ------------------------------------------------------------------------- */

/* Mahony 比例增益 Q15；0.5 = 16384。 */
#define C_MAHONY_KP_Q15                 16384

/* 加速度模长信任区间，1000 mg = 1 g。850–1150 mg 全信任。
 * 700–850 mg 线性增权，1150–1300 mg 线性减权，700 mg 以下和 1300 mg 以上权重为零。 */
#define C_ATT_TRUST_MIN_MG              700
#define C_ATT_TRUST_FULL_LO_MG          850
#define C_ATT_TRUST_FULL_HI_MG          1150
#define C_ATT_TRUST_MAX_MG              1300

/* 启动静置判定：连续 500 ms，任一轴角速度绝对值不超过约 0.10 rad/s，
 * 任一轴相邻样本变化不超过 60 mg，三轴加速度模长在 700–1300 mg。 */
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

/* 传统 BaroAltitude 的置零样本数和有效期。日常组取 8 点，高度台架 A/B 取 32 点。 */
#ifndef BARO_ALT_ZERO_SAMPLES
#define BARO_ALT_ZERO_SAMPLES           FT_BARO_ALT_ZERO_SAMPLES
#endif
#define BARO_ALT_MAX_AGE_MS             2500

/* ------------------------------------------------------------------------- */
/* α–β 垂直估计                                                              */
/* ------------------------------------------------------------------------- */

/* 新有效 HB 的高度残差 r = HB - h_pred，长度单位 m。
 * α 是内部高度的修正系数，每次校正增加 α×r。A 组 7864/65536≈0.12。
 * β 是垂速的修正系数，每次校正增加 β×r/dt_baro。A 组 197/65536≈0.003。
 * Ki 是在线垂直加速度零偏增益，单位 s⁻³，更新量为 −Ki×r×dt_baro。0 关闭积分。
 * dt_baro 是相邻有效气压点的实际间隔，公式里用秒。
 * τ_out 是输出高度 h_out 向内部高度 h_fused 跟踪的时间常数。0 表示直接输出 h_fused。
 * 这四个宏引用上方所选组。调一整组时修改对应的 FT_AB_* 值。 */
#ifndef C_AB_ALPHA_Q16
#define C_AB_ALPHA_Q16                  FT_AB_ALPHA_Q16
#endif
#ifndef C_AB_BETA_Q16
#define C_AB_BETA_Q16                   FT_AB_BETA_Q16
#endif
#ifndef C_AB_KI_Q16
#define C_AB_KI_Q16                     FT_AB_KI_Q16
#endif
#ifndef C_AB_OUTPUT_TAU_MS
#define C_AB_OUTPUT_TAU_MS              FT_AB_OUTPUT_TAU_MS
#endif

/* α–β 的加速度比例、超时、在线零偏边界及开机标定门限。 */
#define C_AB_AZ_SCALE_Q16               65536   /* 垂向 AZ 比例，65536 = 1.0 倍 */
#define C_AB_AZ_GAP_MS                  100     /* IMU 间隔大于此值时跳过预测，ms */
#define C_AB_BARO_TIMEOUT_MS            2500    /* 距最后有效 HB 超过此值则估计过期，ms */
#define C_AB_DT_BARO_MIN_US             100     /* 允许更新在线零偏的最小气压间隔，µs */
#define C_AB_DT_BARO_MAX_MS             750     /* 允许更新在线零偏的最大气压间隔，ms */
#define C_AB_BONLINE_LIMIT_Q16          1311    /* 在线零偏绝对值上限，约 0.02 m/s² */
#define C_AB_ZERO_SAMPLES               32      /* α–β 自己的静止置零气压点数 */
#define C_AB_BIAS_STILL_MS              5000    /* 固定 AZ 零偏标定的最短静止时间，ms */
#define C_AB_BIAS_MIN_SAMPLES           100     /* 固定 AZ 零偏标定的最少有效 IMU 拍数 */

/* ------------------------------------------------------------------------- */
/* 旧 TwoStage / K3 对照与 8 点气压斜率                                     */
/* ------------------------------------------------------------------------- */

#ifndef C_TWO_STAGE_AZ_DIV
#define C_TWO_STAGE_AZ_DIV              4       /* 0.25 倍，仅旧算法对照 */
#endif
/* 旧 TwoStage 高度和垂速共用此权重。20 对应 5% 的 IMU 预测与 95% 的气压结果。 */
#define C_TWO_STAGE_H_WEIGHT_DIV        20
#define C_TWO_STAGE_VZ_LIMIT_Q16        26214   /* 约 0.40 m/s，仅用于超阈次数统计 */
#define C_TWO_STAGE_AZ_GAP_MS           100     /* 超过此 AZ 间隔则跳过旧估计预测，ms */

#ifndef C_K3_BARO_N
#define C_K3_BARO_N                     8       /* 气压垂速拟合最多使用的 HB 点数 */
#endif
#define C_K3_BARO_MAX_AGE_MS            2500    /* 气压垂速窗口允许的最大数据年龄，ms */

/* ------------------------------------------------------------------------- */
/* 高度台架调度                                                              */
/* ------------------------------------------------------------------------- */

#define C_HEIGHT_EST_LOOP_HZ            200
#define C_HEIGHT_EST_POLL_MS            5
#define C_HEIGHT_EST_TELEM_DIV          20      /* 200 Hz / 10 Hz */
#define C_HEIGHT_EST_STATS_MS           1000
#ifndef C_HEIGHT_EST_BARO_RATE
#define C_HEIGHT_EST_BARO_RATE          C_BARO_SAMPLE_HZ
#endif
#ifndef C_HEIGHT_EST_TEMP_RATE
#define C_HEIGHT_EST_TEMP_RATE          C_BARO_TEMP_SAMPLE_HZ
#endif

/* ------------------------------------------------------------------------- */
/* 控制器                                                                    */
/* ------------------------------------------------------------------------- */

/* 遥控超时，ms。 */
#define FLIGHT_CMD_TIMEOUT_MS           200
#define FLIGHT_LINK_TIMEOUT_MS          500

/* 杆量上限、最大倾角（0.01°）、最大偏航角速度（Q10 rad/s）。 */
#define FLIGHT_STICK_MAX                307
#define FLIGHT_MAX_TILT_DEG100          3000
#define FLIGHT_YAW_RATE_MAX_Q10         3072

/* 姿态外环 P 为 1500/256≈5.86。角速度上限为 4096/1024=4 rad/s。横滚与俯仰内环 P 为 0.25，偏航内环 P 为 2.0。 */
#define FLIGHT_ATT_KP_Q8                1500
#define FLIGHT_RATE_LIMIT_Q10           4096
#define FLIGHT_KP_Q8                    64
#define FLIGHT_YAW_KP_Q8                512

/* 角速度内环 I/D 与积分/纠偏限幅。 */
#define FLIGHT_KI_Q16                   0
#define FLIGHT_KD_Q8                    0
#define FLIGHT_RATE_INT_MAX             1000000
#define FLIGHT_CORR_LIMIT_Q10           4096

/* AutoAlt 定高控制参数。垂速采用向下为正，下面的上限和阈值填绝对值。 */
#define AUTO_ALT_DEADZONE               80      /* 中位死区，杆量 ±80，满杆绝对值为 307 */
#define AUTO_ALT_VZ_MAX_Q16             65536   /* 高度环允许的最大目标垂速，1.0 m/s */
#define AUTO_ALT_LOCK_VZ_Q16            3277    /* 回中后锁高的估计垂速绝对值门限，约 0.05 m/s */
#define AUTO_ALT_BRAKE_STEP_Q16         262     /* 每控制拍趋近零的速度步长，200 Hz 时约 0.8 m/s² */
#define AUTO_ALT_HOVER_PWM              166     /* 自动定高使用的悬停基础 PWM */

/* 杆控垂速满杆为 0.10 m/s：上推目标为负，下拉目标为正。 */
#define AUTO_ALT_STICK_VZ_MAX_Q16       6554

/* AutoAlt 垂速环 I = 分子/10，单位 s⁻²。0 表示关闭，3 表示 0.3。
 * 计算每拍积分时，分母再乘控制频率，把连续时间增益折算到单拍。 */
#define AUTO_ALT_VZ_I_DIV               (10 * FLIGHT_LOOP_HZ)
#define AUTO_ALT_VZ_I_NUM               0

/* AutoAlt 高度 P = 3/20 = 0.15 s^-1。 */
#define AUTO_ALT_HEIGHT_P_NUM           3
#define AUTO_ALT_HEIGHT_P_DEN           20

/* AutoAlt 垂速 P = 4.0 s⁻¹。PWM 换算分母 1285816 约等于 2×9.81×65536，
 * 用于把 Q16 目标加速度换算成悬停基础 PWM 的修正量。 */
#define AUTO_ALT_VZ_P_GAIN              4
#define AUTO_ALT_PWM_SCALE              1285816

/* 高度估计失效交回手动时，每拍走 4 个杆量单位。输出限幅 ±1000 也是内部杆量。 */
#define AUTO_ALT_RETURN_STEP            4
#define AUTO_ALT_OUT_LIMIT              1000

/* ------------------------------------------------------------------------- */
/* K3 纯气压定高候选                                                         */
/* ------------------------------------------------------------------------- */

/* 两个候选共用：
 *   高度/垂速截止频率见“K3 定高与杆量控垂速”区域的
 *   C_BARO64_K3_HEIGHT_FC_HZ / C_BARO64_VZ_FC_HZ，默认换算
 *   3000 ms / 2000 ms；纯诊断版高度仍为 C_BARO64_HEIGHT_TAU_MS=500 ms。
 *   修正限幅 40 个推力单位（约 18 PWM），每控制拍最多变化 1 个单位。
 *   第二次按键或气压失效后每拍走 4 个单位平滑交回手动，内部油门限幅 ±1000。
 * 单位约定：估计器高度 m、垂速 m/s 向上为正；推力修正和油门为 0.46 PWM/单位。 */
#define C_K3_HOLD_TRIM_LIMIT            40
#define C_K3_HOLD_TRIM_STEP             1
#define C_K3_HOLD_RETURN_STEP           4
#define C_K3_HOLD_OUT_LIMIT             1000
/* K3 候选诊断帧 K6 的发送周期，ms。 */
#define C_K3_HOLD_TELEM_MS              200

/* ==================== K3 定高与杆量控垂速 ====================
 * 仅用于 C_BARO64_K3_CASCADE_HOVER166（新版 K3 候选）。
 * 中位（|油门杆量| <= 死区）走高度外环定高；离中走杆量直接控垂速。
 * 两种模式共用同一个垂速 PI 和积分状态，切换时不重置积分。
 * 杆量为 ±307，以下升降限速都填正数幅值；控制代码转成 NED
 * （向下为正）符号。正常 IDE 构建直接读取本区默认值。
 */

/* 杆量控垂速（离中分支）：
 * 满杆上升/下降目标垂速，正数幅值，mm/s；默认 1500 / 500。
 * 死区边缘目标为 0，满杆为目标值，中间按超出死区的杆量线性映射。 */
#define C_K3_HOLD_STICK_VZ_UP_MM_S      1500
#define C_K3_HOLD_STICK_VZ_DOWN_MM_S    500
/* 油门中位死区，杆量单位（0..307 的绝对值），默认 30。
 * |manual_throttle| <= 该值=中位定高；> 该值=杆量控垂速。
 * 生效分支：K3Hold 的 s_center_mode 判定。 */
#define C_K3_HOLD_STICK_CENTER_DEADBAND 30

/* 中位定高分支（当前新版 K3）：
 * 高度 P，Q16，1/s，默认 9830（0.15 s^-1）。
 * 目标垂速 = P ×（目标高度 - 估计高度），直接送入共用垂速环；
 * 当前新版 K3 不再做 ±0.10/0.05 m/s 的前置高度误差裁剪或后置垂速限幅。
 * 下面两个升/降限速只保留给历史锁存油门 P–PI 回退
 * （C_BARO64_K3_CASCADE）；当前新版 K3 中位不使用。 */
#define C_K3_HOLD_H_P_Q16               9830
/* 历史锁存回退用的中位目标升/降限速，正数幅值，mm/s。 */
#define C_K3_HOLD_VZ_UP_MM_S            100
#define C_K3_HOLD_VZ_DOWN_MM_S          50

/* 共用垂速环（中位/离中都用）：
 * 垂速 P，1/s，默认 4；
 * 垂速 I = NUM/DIV，1/s²，默认 1/(10×控制频率) = 0.10 s^-2；
 * 积分限幅 C_K3_HOLD_HOVER_I_LIMIT_Q16，Q16 m/s²，默认 2571632 ≈ 4g
 * 的积分状态行程；最终 a_cmd 仍夹到 C_K3_HOLD_ACC_LIMIT_Q16（2g）。
 * 在 176 PWM 附近，2g 约相当于 ±176 PWM / ±386 杆量，足以覆盖悬停
 * 油门偏差；多出的状态行程用于切入 P 初始化和反向退积分。
 * 控制代码用当前实际总 PWM 线性化；锁存油门回退仍用
 * C_K3_HOLD_VZ_I_LIMIT_Q16 = 65536（约 1 m/s²）。 */
#ifndef C_K3_HOLD_VZ_P
#define C_K3_HOLD_VZ_P                  4       /* 垂速 P，s^-1 */
#endif
#define C_K3_HOLD_VZ_I_NUM              1       /* 垂速 I 分子 */
#define C_K3_HOLD_VZ_I_DIV              (10 * FLIGHT_LOOP_HZ)
#define C_K3_HOLD_HOVER_I_LIMIT_Q16     2571632 /* Q16 m/s²，约 4g 状态行程 */
#define C_K3_HOLD_VZ_I_LIMIT_Q16        65536   /* 锁存回退用，约 1 m/s² */

/* 共用安全限幅：加速度指令 Q16 m/s²，1285816 ≈ 2g；
 * 用于 P 项初始化和 a_cmd 最终限幅。 */
#define C_K3_HOLD_ACC_LIMIT_Q16         1285816
/* Q16 加速度换 PWM 的分母，约 2×9.81×65536；共用。 */
#define C_K3_HOLD_PWM_SCALE             1285816

/* 气压估计截止频率（可直接填小数 Hz）：
 *   高度 C_BARO64_K3_HEIGHT_FC_HZ，默认 0.05305165 Hz；按
 *     τ=1/(2πf_c) 编译期换算为 3000 ms，只用于 K3/电机诊断高度。
 *   垂速 C_BARO64_VZ_FC_HZ，默认 0.07957747 Hz；换算 2000 ms，两版共用。
 *   纯 64 Hz 诊断高度仍用 C_BARO64_HEIGHT_TAU_MS=500 ms（保持原响应）。
 * 截止频率在编译期折算成整数毫秒；逐样本只用整数
 * alpha = dt/(tau+dt)，不引入软浮点。
 */
#ifndef C_BARO64_K3_HEIGHT_FC_HZ
#define C_BARO64_K3_HEIGHT_FC_HZ        (0.05305165f)
#endif
#ifndef C_BARO64_VZ_FC_HZ
#define C_BARO64_VZ_FC_HZ               (0.07957747f)
#endif

/* 纯 P 回退候选（C_BARO64_K3_CAND）：
 * 高度误差 Q16 米除以 P_DIV 得到推力修正；P_DIV=819 对应历史 K3 台架
 * 简单 P 的保守初值：1 m 约 80 个推力单位。垂速只用于记录；阻尼以
 * 毫秒时间常数配置，0 表示关闭，初值 0。 */
#define C_K3_HOLD_P_DIV                 819
#define C_K3_HOLD_VZ_DAMP_MS            0

#endif /* FLIGHT_TUNING_H */
