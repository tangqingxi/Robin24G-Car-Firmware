#ifndef FLIGHT_MODEL_H
#define FLIGHT_MODEL_H

/*
 * 机型物理参数唯一来源。
 *
 * 本文件集中保存整机质量、力臂、悬停参考、三轴惯量和反扭矩比。
 * 其他模块只能通过本文件的宏引用这些参数，避免同一物理量在多处出现
 * 不同数值。三轴名称统一使用 roll、pitch、yaw。
 *
 * 惯量为模型估算值，不是实机测量结果；反扭矩比为参考初值。
 * 这些参数直接参与控制：惯量进入力矩换算，力臂/推力系数/反扭矩比进入
 * 推力分配。校准标志只用于说明参数来源，不再作为是否启用控制的开关。
 */

/* 整机质量：42.1 g。测试可通过 -DMODEL_MASS_MG=... 覆盖。 */
#ifndef MODEL_MASS_MG
#define MODEL_MASS_MG                   42100
#endif

/* 力臂：roll 0.040 m，pitch 0.048 m。
 * 同时提供毫米整数和 Q16 米，供力矩分配到推力时使用。 */
#define MODEL_ARM_ROLL_MM               40
#define MODEL_ARM_PITCH_MM              48
#define MODEL_ARM_ROLL_Q16              ((MODEL_ARM_ROLL_MM * 65536 + 500) / 1000)
#define MODEL_ARM_PITCH_Q16             ((MODEL_ARM_PITCH_MM * 65536 + 500) / 1000)

/* 悬停参考：176 PWM，来自旧 K3 候选设定。
 * 只用于派生 k_pwm 和增益初值，不改变 MotorMixer 的基础油门中位 190 PWM。 */
#ifndef MODEL_HOVER_PWM
#define MODEL_HOVER_PWM                 176
#endif

/* 三轴转动惯量，单位 kg·m²；Q20。
 * 模型估算值：3.5e-5 / 6.0e-5 / 9.0e-5 kg·m²，
 * Q20 四舍五入后为 37 / 63 / 94，直接参与力矩换算。
 * 测试可通过 -DMODEL_INERTIA_*_Q20=... 覆盖，用于验证惯量变化。 */
#ifndef MODEL_INERTIA_ROLL_Q20
#define MODEL_INERTIA_ROLL_Q20          37      /* 3.5e-5 kg·m² */
#endif
#ifndef MODEL_INERTIA_PITCH_Q20
#define MODEL_INERTIA_PITCH_Q20         63      /* 6.0e-5 kg·m² */
#endif
#ifndef MODEL_INERTIA_YAW_Q20
#define MODEL_INERTIA_YAW_Q20           94      /* 9.0e-5 kg·m² */
#endif

/* 惯量来源标志：0=模型估算，1=实机测量。只说明来源，不改变控制路径。 */
#ifndef MODEL_INERTIA_CALIBRATED
#define MODEL_INERTIA_CALIBRATED        0
#endif

/* 单桨反扭矩与拉力之比 κ = 0.006 N·m/N，参考初值；Q16。
 * 0.006 × 65536 = 393.216，四舍五入为 393。 */
#define MODEL_KAPPA_Q16                 393

/* 重力加速度 9.80665 m/s²；Q16。 */
#define MODEL_GRAVITY_Q16               642710

/*
 * 由整机质量和悬停 PWM 派生：
 *   k_pwm = m·g / (4·N_hover²)，单位 N/PWM²。
 * Q30，1 LSB = 1/2^30 N/PWM²。
 * 42.1 g、176 PWM 时约 3.33e-6 N/PWM²，即 Q30 3577。
 * 推力分配器用它把基础 PWM 换算成推力、再把推力换算回 PWM。
 * 修改 MODEL_MASS_MG 或 MODEL_HOVER_PWM 后本宏自动更新。
 */
#define MODEL_K_PWM_Q30 \
	(((long long)MODEL_MASS_MG * MODEL_GRAVITY_Q16 * 16384LL) / \
	 (1000000LL * 4LL * MODEL_HOVER_PWM * MODEL_HOVER_PWM))

/*
 * 反扭矩系数 = κ × k_pwm，单位 N·m/PWM²。
 * Q40，1 LSB = 1/2^40 N·m/PWM²。
 * 42.1 g、176 PWM、κ=0.006 时约 2.00e-8 N·m/PWM²，即 Q40 21970。
 * 修改质量、悬停 PWM 或 κ 后本宏自动更新。
 */
#define MODEL_K_TAU_Q40 \
	(((long long)MODEL_MASS_MG * MODEL_GRAVITY_Q16 * MODEL_KAPPA_Q16 * 256LL) / \
	 (1000000LL * 4LL * MODEL_HOVER_PWM * MODEL_HOVER_PWM))

#endif /* FLIGHT_MODEL_H */
