#ifndef FLIGHT_MODEL_H
#define FLIGHT_MODEL_H

/*
 * 机型物理参数唯一来源。
 *
 * 本文件集中保存整机质量、力臂、悬停参考、三轴转动惯量和反扭矩比，
 * 其他模块只能引用这里的宏，避免同一物理量出现多个数值。三轴名称
 * 统一使用 roll、pitch、yaw，正方向按机体 FRD（右、前、下）右手定则。
 *
 * 物理单位：质量 kg、长度 m、转动惯量 kg·m²、反扭矩比 N·m/N、
 * 重力加速度 m/s²。逐拍控制只读定点整数，物理值在构建期四舍五入成
 * 定点常量；各宏旁给出整数与物理量的换算关系及数值举例。
 *
 * 惯量为模型估算值，不是实机测量结果；反扭矩比为参考初值。
 * 这些参数直接参与控制：惯量进入力矩换算，力臂、推力系数和反扭矩比
 * 进入四路推力分配。MODEL_INERTIA_CALIBRATED 只说明参数来源，
 * 不是是否启用控制的开关。
 */

/* 整机质量：42.1 g = 42100 mg = 0.0421 kg。
 * 1 mg = 10^-6 kg；测试可通过 -DMODEL_MASS_MG=... 覆盖。 */
#ifndef MODEL_MASS_MG
#define MODEL_MASS_MG                   42100
#endif

/* 力臂：roll 0.040 m、pitch 0.048 m，即电机到对应机体轴的力臂长度。
 * 毫米整数便于阅读，定点米供力矩分配使用：整数 65536 表示 1 m，
 * 40 mm -> 2621/65536 ≈ 0.040 m，48 mm -> 3146/65536 ≈ 0.048 m。 */
#define MODEL_ARM_ROLL_MM               40
#define MODEL_ARM_PITCH_MM              48
#define MODEL_ARM_ROLL_Q16              ((MODEL_ARM_ROLL_MM * 65536 + 500) / 1000)
#define MODEL_ARM_PITCH_Q16             ((MODEL_ARM_PITCH_MM * 65536 + 500) / 1000)

/* 悬停参考：176 个 PWM 占空比计数（计数器周期 400，占空比 176/400 = 0.44），
 * 来自旧 K3 候选设定。只用于派生 k_pwm 和增益初值，
 * 不改变 MotorMixer 的基础油门中位 190 计数。 */
#ifndef MODEL_HOVER_PWM
#define MODEL_HOVER_PWM                 176
#endif

/* 三轴转动惯量，单位 kg·m²；整数按 2^20 缩放，整数/1048576 = kg·m²。
 * 模型估算值：roll 3.5e-5、pitch 6.0e-5、yaw 9.0e-5 kg·m²，
 * 四舍五入后为 37 / 63 / 94（约 3.53e-5 / 6.01e-5 / 8.96e-5 kg·m²），
 * 直接参与力矩换算。测试可通过 -DMODEL_INERTIA_*_Q20=... 覆盖。 */
#ifndef MODEL_INERTIA_ROLL_Q20
#define MODEL_INERTIA_ROLL_Q20          37      /* 约 3.5e-5 kg·m² */
#endif
#ifndef MODEL_INERTIA_PITCH_Q20
#define MODEL_INERTIA_PITCH_Q20         63      /* 约 6.0e-5 kg·m² */
#endif
#ifndef MODEL_INERTIA_YAW_Q20
#define MODEL_INERTIA_YAW_Q20           94      /* 约 9.0e-5 kg·m² */
#endif

/* 惯量来源标志：0=模型估算，1=实机测量。只说明数据来源，不改变控制路径。 */
#ifndef MODEL_INERTIA_CALIBRATED
#define MODEL_INERTIA_CALIBRATED        0
#endif

/* 单桨反扭矩与拉力之比 κ，单位 N·m/N，参考初值 0.006。
 * 整数按 65536 缩放：393/65536 ≈ 0.00600 N·m/N。 */
#define MODEL_KAPPA_Q16                 393

/* 重力加速度 g 的定点近似，单位 m/s²：整数按 65536 缩放，
 * 642710/65536 ≈ 9.80624 m/s²，用于近似标准重力 9.80665 m/s²。 */
#define MODEL_GRAVITY_Q16               642710

/*
 * 由整机质量和悬停 PWM 派生的单路推力系数：
 *   k_pwm = m·g / (4·N_hover²)，单位 N/PWM²。
 * 整数按 2^30 缩放，整数/1073741824 = N/PWM²；
 * 42.1 g、176 PWM 时约 3.33e-6 N/PWM²，即整数 3577。
 * 分配器用它把 PWM 计数换算成单路推力，再把推力反解成 PWM 计数。
 * 修改 MODEL_MASS_MG 或 MODEL_HOVER_PWM 后本宏自动更新。
 */
#define MODEL_K_PWM_Q30 \
	(((long long)MODEL_MASS_MG * MODEL_GRAVITY_Q16 * 16384LL) / \
	 (1000000LL * 4LL * MODEL_HOVER_PWM * MODEL_HOVER_PWM))

/*
 * 反扭矩系数 = κ × k_pwm，单位 N·m/PWM²。
 * 整数按 2^40 缩放，整数/1099511627776 = N·m/PWM²；
 * 42.1 g、176 PWM、κ=0.006 时约 2.00e-8 N·m/PWM²，即整数 21970。
 * 修改质量、悬停 PWM 或 κ 后本宏自动更新。
 */
#define MODEL_K_TAU_Q40 \
	(((long long)MODEL_MASS_MG * MODEL_GRAVITY_Q16 * MODEL_KAPPA_Q16 * 256LL) / \
	 (1000000LL * 4LL * MODEL_HOVER_PWM * MODEL_HOVER_PWM))

#endif /* FLIGHT_MODEL_H */
