/*
 * FlightTuning.h
 *
 * 机载飞控基线的手动调参入口：日常只填写物理单位，构建工具在构建期
 * 换算成定点常量，逐拍路径只读整数、不执行浮点。
 *
 * 当前 feat/next 的估计链：
 *   64 Hz / OSR8 温补压力 → 气压零点与 HB → 200 Hz 控制拍更新 5 Hz
 *   高度低通 → 最近 130 个滤后高度点的最小二乘垂速。
 *
 * 单位与符号约定：
 *   - 估计器高度 h、垂速 v_up 向上为正，单位 m、m/s；
 *   - Altitude 控制器内部转成 NED 计算，z 和 v_D 向下为正；
 *   - 姿态角与角速度使用机体 FRD 三轴，roll/pitch/yaw 按右手定则；
 *   - 带 MS 或 US 后缀的时间宏直接按毫秒或微秒填写。
 *
 * 定点编码只在构建工具或接口边界换算：
 *   整数/65536 = 物理值（65536 表示 1.0），用于 m、m/s、m/s² 等；
 *   整数/32768 = 物理值（32768 表示 1.0），用于无量纲增益和四元数；
 *   整数/1024  = 物理值（1024 表示 1.0），用于 rad/s 和 rad；
 *   整数/256   = 物理值（256 表示 1.0），用于 Q8 杆量。
 * 例如 16384（Q15）表示 0.5，1024（Q10）表示 1.0 rad/s，
 * 65536（Q16）表示 1.0 m/s 或 1 m。
 */
#ifndef FLIGHT_TUNING_H
#define FLIGHT_TUNING_H

/* ------------------------------------------------------------------------- */
/* 采样与姿态                                                                */
/* ------------------------------------------------------------------------- */

/* 飞控主循环 / IMU 调度频率，Hz。200 Hz 是运行频率，不是版本开关；
 * 对应 5 ms 控制周期，调度预算和按拍计时都按 5 ms 核算。 */
#define C_IMU_SAMPLE_HZ                 200
#define FLIGHT_LOOP_HZ                  C_IMU_SAMPLE_HZ

/* 台架姿态文本读取率，Hz；飞控构建由 FLIGHT_LOOP_HZ 调度，
 * 400 Hz 对应 2500 µs 间隔。 */
#define C_ATT_SAMPLE_HZ                 400
#define C_ATT_SAMPLE_US                 (1000000 / C_ATT_SAMPLE_HZ)

/* 台架姿态文本和统计文本频率，Hz。 */
#define C_ATT_TX_HZ                     14
#define C_ATT_STAT_HZ                   1

/* 传感器原始计数与 SI 的换算：
 *   加速度 2048 LSB = 1 g ≈ 9.80665 m/s²，即 1 LSB ≈ 0.00479 m/s²；
 *   陀螺 16.4 LSB = 1 °/s（宏以 ×10 存为 164）；换算角速度时先除以
 *   16.4 得 °/s，再乘 π/180 得 rad/s。 */
#define C_ACC_LSB_PER_G                 2048
#define C_GYRO_LSB_PER_DPS_X10          164

/* 陀螺片内 UI 低通档位：3 = ODR/16，标称截止 50 Hz。 */
#define C_GYRO_LPF_SEL                  3
#define C_GYRO_LPF_HZ_NOMINAL           50

/* 加速度一阶低通：1=启用，0=旁路。时间常数 5305 µs，
 * 对应截止频率 1/(2πτ) ≈ 30 Hz。 */
#define C_ACC_LPF_EN                    1
#define C_ACC_LPF_TAU_US                5305

/* ------------------------------------------------------------------------- */
/* 气压采样与零点                                                            */
/* ------------------------------------------------------------------------- */

/* 温补压力默认 64 Hz / OSR8，温度 1 Hz / OSR1。IDE 和独立构建显式
 * 传入同样的值；这里保留默认值，便于主机回归直接编译。
 * OSR8 下采样率超过 64 Hz 会超出单次转换的时间预算，构建期直接报错。 */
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

/* 开机静置零点：至少持续 8 s（8000 ms），且至少采集 32 个有效压力样本。 */
#define C_BARO_ZERO_MS                  8000
#define C_BARO_MIN_ZERO_SAMPLES         32u

/* B6 遥测周期，ms。B6 只回传温补压力、HB、时间戳和四路 PWM 计数。 */
#define C_BARO_TELEM_MS                 100

/* 飞控温补温度源：0=最新有效温度，1=最近 3 次有效温度平均。 */
#define C_BARO_TEMP_AVG3                0

/* 飞控气压服务：启动后等待 5000 ms 再开始采样；压力样本有效期 2500 ms；
 * 每拍最多推进 1000 µs 的采样/温补预算；单步未就绪时 2 ms 后重试，
 * 最多重试 3 次。 */
#define C_BARO_START_MS                 5000
#define C_BARO_MAX_AGE_MS               2500
#define C_BARO_STEP_BUDGET_US           1000
#define C_BARO_RETRY_MS                 2
#define C_BARO_RETRY_MAX                3u

/* ------------------------------------------------------------------------- */
/* 姿态与校准                                                                */
/* ------------------------------------------------------------------------- */

/* Mahony 比例增益：整数 32768 表示 1.0，16384 即 0.5（正式基线）。 */
#define C_MAHONY_KP_Q15                 16384

/* 姿态估计 Kp 在线对比固件：固定三组增益 2.0 / 6.0 / 10.0。
 * 对应整数 65536 / 196608 / 327680，都超过 s16 能表示的范围；
 * Euler_UpdateKp 用分段的 32 位无符号乘法和对称舍入，支持到 10.0。 */
#define FLIGHT_ATT_KP_BENCH_0_Q15       65536
#define FLIGHT_ATT_KP_BENCH_1_Q15       196608
#define FLIGHT_ATT_KP_BENCH_2_Q15       327680

/* 加速度模长信任区间，1000 mg = 1 g ≈ 9.80665 m/s²。
 * 850–1150 mg 全信任；低于 700 mg 或高于 1300 mg 完全不信任，
 * 中间区间按距离线性过渡。 */
#define C_ATT_TRUST_MIN_MG              700
#define C_ATT_TRUST_FULL_LO_MG          850
#define C_ATT_TRUST_FULL_HI_MG          1150
#define C_ATT_TRUST_MAX_MG              1300

/* 启动静置判定：连续 500000 µs（500 ms）内，三轴角速度绝对值不超过
 * 102/1024 ≈ 0.0996 rad/s（约 5.7 °/s），相邻加速度样本变化不超过 60 mg，
 * 且加速度模长保持在 700–1300 mg。 */
#define C_ATT_INIT_STILL_US             500000
#define C_ATT_INIT_GYRO_MAX_Q10         102
#define C_ATT_INIT_ACC_DEV_MG           60
#define C_ATT_INIT_ACC_LO_MG            700
#define C_ATT_INIT_ACC_HI_MG            1300

/* 相邻有效 IMU 样本间隔超过 1000×100 µs = 100 ms 时，判定数据中断，
 * 重建姿态积分端点，避免跨过长的空白区间继续积分。 */
#define C_ATT_MAX_GAP_100US             1000

/* 单次姿态更新保护：dt 超过 500×100 µs = 50 ms，或单步转动超过
 * 1024/1024 = 1 rad 时拒绝该拍，防止陈旧数据造成大步长和定点溢出。 */
#define C_ATT_MAX_UPDATE_DT_100US       500
#define C_ATT_MAX_STEP_Q10              1024

/* ------------------------------------------------------------------------- */
/* 遥控与安全                                                                */
/* ------------------------------------------------------------------------- */

/* 遥控超时：指令 200 ms（40 个 200 Hz 控制拍）未更新即失效；
 * 整条链路 500 ms（100 拍）无包即判定失联。 */
#define FLIGHT_CMD_TIMEOUT_MS           200
#define FLIGHT_LINK_TIMEOUT_MS          500

/* ------------------------------------------------------------------------- */
/* 手动给定（ManualSetpoint）                                                */
/* ------------------------------------------------------------------------- */
/* 日常只改本区块，直接填写物理单位；构建工具会换算成定点常量。
 * 杆量沿用 RcInput/MotorMixer 的 MOTOR_STICK_MAX=307 原始计数，不在此重复。
 * 右滚、前推、右偏航、上推油门为正；内部归一化到满杆 1.0（Q15 的 32768）
 * 只存在于实现内部，调参时按物理量填写即可。 */

/* 两种模式共用的最大倾角，单位度；初值 30.0°。
 * Stabilized 直接用它限制期望姿态；Altitude 的水平加速度上限
 * g×tan(倾角) 由构建工具从这唯一参数派生。
 * 允许 0° < 倾角 ≤ 45°，避免 tan 趋于无穷和定点溢出。 */
#ifndef FLIGHT_MAX_TILT_DEG
#define FLIGHT_MAX_TILT_DEG             35.0f
#endif

/* 两种模式共用：偏航满杆角速度，单位 rad/s；初值 1.0 rad/s（约 172 °/s）。 */
#define FLIGHT_YAW_RATE_MAX_RAD_S       1.0f

/* Altitude：油门中位死区，单位为 RcInput 解码后的原始杆量计数
 * （满杆 ±307）；落入 ±30 计数时保持锁高或目标垂速为零。 */
#define FLIGHT_ALT_STICK_DEADBAND       30
/* Altitude：离中满杆目标垂速，单位 m/s，均填正的速度大小。
 * 上推油门 0.50 m/s 上升；下拉油门 0.25 m/s 下降。
 * 输出给控制器时按 NED 转成向下为正的垂速给定。 */
#define FLIGHT_ALT_VZ_UP_MPS            0.75f
#define FLIGHT_ALT_VZ_DOWN_MPS          0.50f
/* Altitude 垂向 P–PID（物理单位，构建期换算成定点常量）：
 *   高度 P 1.00 1/s：高度误差(m) → 目标垂速(m/s)；
 *   垂速 P 2.00 1/s：垂速误差(m/s) → 垂向加速度(m/s²)；
 *   垂速 I 0.0 1/s²；垂速 D 0.0 无量纲。
 * 本版 Kz=1.00、Kvp=2.00；I/D 默认关闭。 */
#define FLIGHT_ALT_POS_P                0.00f
#define FLIGHT_ALT_VZ_P                 0.00f
#define FLIGHT_ALT_VZ_I                 0.0f
#define FLIGHT_ALT_VZ_D                 0.0f

/* ------------------------------------------------------------------------- */
/* 姿态与角速度控制                                                          */
/* ------------------------------------------------------------------------- */
/* 日常只改本区块的物理单位小数；构建工具换算成定点常量，逐拍路径只读整数。
 * 姿态 P 单位 1/s，把姿态角误差(rad)映射成目标角速度(rad/s)。
 * 本版滚转/俯仰/偏航 = 5.0 / 5.0 / 3.0。 */
#define FLIGHT_MC_ATT_KP_ROLL           4.0f
#define FLIGHT_MC_ATT_KP_PITCH          5.0f
#define FLIGHT_MC_ATT_KP_YAW            3.0f

/* 角速度 PID：P 单位 1/s，I 单位 1/s²，D 无量纲。
 * P 把角速度误差(rad/s)映射成目标角加速度(rad/s²)。
 * 本版滚转/俯仰/偏航 = 28.0 / 17.0 / 18.5；I、D 默认关闭。 */
#define FLIGHT_MC_RATE_KP_ROLL          28.0f
#define FLIGHT_MC_RATE_KP_PITCH         17.0f
#define FLIGHT_MC_RATE_KP_YAW           18.5f
#define FLIGHT_MC_RATE_KI_ROLL          3.0f
#define FLIGHT_MC_RATE_KI_PITCH         8.5f
#define FLIGHT_MC_RATE_KI_YAW           0.0f
#define FLIGHT_MC_RATE_KD_ROLL          0.0f
#define FLIGHT_MC_RATE_KD_PITCH         0.0f
#define FLIGHT_MC_RATE_KD_YAW           0.0f

/* ------------------------------------------------------------------------- */
/* 垂向估计                                                                  */
/* ------------------------------------------------------------------------- */

/* 估计器：高度一阶低通截止频率，Hz。构建时自动换算成每个控制拍的
 * 新值权重并写入 flight/estimation/BaroVerticalAlpha.h；逐拍只读整数。
 * 当前 5 Hz 对应整数 9509（9509/65536 ≈ 0.145；改 Hz 后自动更新）。 */
#ifndef C_VERTICAL_HEIGHT_FC_HZ
#define C_VERTICAL_HEIGHT_FC_HZ         (5.0f)
#endif
/* 垂速拟合点数：取最近 N 个 200 Hz 控制拍的滤后高度点做最小二乘斜率。
 * 窗口填满且压力未过期才输出有效高度/垂速估计。
 * 130 点 = 130×5 ms = 650 ms。 */
#ifndef C_VERTICAL_VZ_WINDOW_POINTS
#define C_VERTICAL_VZ_WINDOW_POINTS     130u
#endif

/* 调参速查：控制周期 200 Hz → 5 ms；高度低通 5 Hz（每拍新值权重约 0.145）；
 * 垂速窗口 130 点 × 5 ms = 650 ms。 */

#endif /* FLIGHT_TUNING_H */
