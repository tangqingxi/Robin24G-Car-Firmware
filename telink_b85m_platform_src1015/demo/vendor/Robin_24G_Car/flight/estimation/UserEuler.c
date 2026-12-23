//********************************************************************
/*
 * UserEuler.c
 *
 *  定点四元数姿态估计（Mahony 互补滤波）
 *    - 陀螺仪相邻角速度梯形积分推进四元数；
 *    - 加速度计只做比例纠偏，模长明显偏离 1g 时降低/暂停；
 *    - 上电由一段静止样本的平均加速度定横滚/俯仰（允许斜放、倒放），偏航置 0；
 *    - 每次更新后归一化。
 *
 *  数据流：
 *    校准后的陀螺角速度（rad/s）与加速度（mg）
 *      → 陀螺梯形积分推进 q
 *      → 加速度预测方向与实际方向叉积，得到比例纠偏
 *      → 归一化 q
 *      → 控制层用 q 算目标角速度，日志同时保存原始 q 整数。
 *
 *  坐标与符号：
 *    - q 表示机体 FRD（前-右-下）到水平系 H（Z 向下、X 取上电时机头方向）
 *      的旋转；静止正放时加速度计三轴约为 (0,0,-1g)；
 *    - 横滚/俯仰由比力方向唯一确定，偏航上电置 0，靠陀螺积分维持；
 *    - 没有磁力计，偏航会随时间缓慢漂移，这是硬件限制，不是滤波器
 *      可以把绝对偏航“修回来”的。
 *
 *  数值编码：
 *    - 四元数 32768 表示 1.0；角速度 1024 表示 1 rad/s；
 *      加速度 1000 表示 1g；dt_100us 每 10000 个计数为 1s。
 *
 *  失败策略：
 *    - 加速度模长不可信时只降低/暂停加速度纠偏，陀螺仍积分；
 *    - 时间间隔过大、单步旋转过大、四元数状态异常、归一化溢出时，
 *      本拍返回 0，保留上一拍姿态，并让控制层禁止本拍输出；
 *    - 所有舍入余数都留到下一拍，避免长期固定方向偏置。
 *
 *  全部 32 位整数实现（工具链没有 libgcc/软浮点，不能用 float）。
 *  配置全部来自 UserEuler.h，本文件不再重复定义阈值。
 */
//********************************************************************
#include "UserEuler.h"
//********************************************************************

// 积分除余优化开关：0=保留原来的 / 与 % 两条路径（对照基线），
// 1=只做一次除法，再用商乘回求余（交付默认值）。
#ifndef C_EULER_DIV_OPT
#define C_EULER_DIV_OPT 1
#endif

// 32 位无符号整数平方根，结果向下取整；用于模长和归一化，避免链接浮点库。
static att_u32 euler_isqrt(att_u32 x)
{
	att_u32 res = 0;
	att_u32 bit = 1u << 30;

	while (bit > x) {
		bit >>= 2;
	}
	while (bit) {
		if (x >= res + bit) {
			x -= res + bit;
			res = (res >> 1) + bit;
		} else {
			res >>= 1;
		}
		bit >>= 2;
	}
	return res;
}

// atan2 近似：输入同一比例的 y、x（32768 表示 1.0），输出 0.01 度，
// 范围 (-18000, 18000]；z 为小值与大值的比值。
//   atan(z) ≈ 45°·z + z(1-z)(14.02° + 3.80°·z)，z ∈ [0,1]，误差 < 0.15°
static att_i32 euler_atan2_deg100(att_i32 y, att_i32 x)
{
	att_i32 ax = (x < 0) ? -x : x;
	att_i32 ay = (y < 0) ? -y : y;
	att_i32 z, deg, t1, t2, corr;
	att_u8 swap = 0;

	if (ax == 0 && ay == 0) {
		return 0;
	}
	if (ay > ax) {              // 保证 z = 小/大 ∈ [0,1]
		att_i32 tmp = ax;
		ax = ay;
		ay = tmp;
		swap = 1;
	}

	z = (att_i32)(((att_u32)ay << 15) / (att_u32)ax);       // 小值/大值，32768 表示 1.0

	deg = (45000 * z) >> 15;                                // 45°·z（0.001°）
	t1  = (z * (ATT_Q15_ONE - z)) >> 15;                    // z(1-z)，32768 表示 1.0
	t2  = 14020 + ((3800 * z) >> 15);                       // 14.02° + 3.80°·z（0.001°）
	corr = (t1 * t2) >> 15;
	deg += corr;

	if (swap) {
		deg = 90000 - deg;                                  // 90° - atan(1/z)
	}
	if (x < 0) {
		deg = 180000 - deg;
	}
	if (y < 0) {
		deg = -deg;
	}
	return deg / 10;                                        // 0.001° → 0.01°
}

// 对称舍入的右移：正负都按四舍五入，避免负值向下取整带来的系统性偏置
static att_i32 euler_round_shift(att_i32 v, att_u8 shift)
{
	att_i32 half = (att_i32)1 << (shift - 1);

	if (v >= 0) {
		return (v + half) >> shift;
	}
	return -(((-v) + half) >> shift);
}

#if C_ATT_KP_BENCH
/*
 * 32 位有界纠偏乘法：kp 是比例增益（32768 表示 1.0，三组为
 * 2.0/6.0/10.0，即 65536/196608/327680），ex 是叉积误差
 * （32768 表示 1.0 的正弦误差）。
 * 直接相乘会超过 32 位，因此把 kp 拆成高位和低位分别相乘，
 * 再做对称舍入，不调用 64 位乘法。
 *
 * 结果 (kp×ex)>>20 已换算回角速度计数（1024 表示 1 rad/s），
 * 三组增益的纠偏量按 1:3:5 增长，不会在 TC32 上被截断成同一个值。
 */
static att_i32 euler_corr_q10(att_i32 kp_q15, att_i32 ex)
{
	att_u32 hi, lo, abs_ex, a, b, q, rem;
	att_u8 neg;

	if (kp_q15 <= 0 || ex == 0) {
		return 0;
	}
	neg = (ex < 0) ? 1u : 0u;
	abs_ex = (att_u32)(neg ? -ex : ex);

	hi = (att_u32)kp_q15 >> 15;          // 增益高位，最大 10
	lo = (att_u32)kp_q15 & 0x7FFFu;      // 增益低位，最大 32767
	a = hi * abs_ex;                     // 高位乘积，最大约 327680
	b = lo * abs_ex;                     // 低位乘积，小于 2^30
	q = a >> 5;                          // 高位部分先右移，得到结果整数段
	rem = ((a & 31u) << 15) + b;         // 合并剩余低位，小于 2^31
	q += (rem + (1u << 19)) >> 20;       // 剩余部分四舍五入后并入
	return neg ? -(att_i32)q : (att_i32)q;
}
#endif /* C_ATT_KP_BENCH */

// 带余数的平均：avg = sum/2，余数累积到下一拍，长期没有取整偏置
//   （直接用 >>1 或四舍五入都会让"0/-1 交替"这类输入产生固定方向漂移）
static att_i32 euler_avg2(att_i32 *rem, att_i32 sum)
{
	att_i32 avg = sum >> 1;         // 向下取整
	att_i32 r = sum & 1;            // 0 或 1（负数同样是 1）

	*rem += r;
	if (*rem >= 2) {
		avg += 1;
		*rem -= 2;
	}
	return avg;
}

// 正常四元数分量绝对值不应超过约 1.22（40000/32768）；
// 超限说明状态已损坏，不能再用于积分和归一化。
static att_u8 euler_q_sane(const att_i32 q[4])
{
	att_u8 i;

	for (i = 0; i < 4; i++) {
		if (q[i] > 40000 || q[i] < -40000) {
			return 0;
		}
	}
	return 1;
}

// 异常更新后丢弃这一步的积分端点/余数，但保留上一拍有效四元数
static void euler_abort_step(euler_q_t *m, att_u32 t_ms)
{
	att_u8 i;

	m->have_prev = 0;
	for (i = 0; i < 4; i++) {
		m->dq_rem[i] = 0;
	}
	for (i = 0; i < 3; i++) {
		m->trap_rem[i] = 0;
	}
	m->t_ms = t_ms;
}

// 四元数归一化：把 q 拉回单位模长，只消除数值漂移。
// 先检查分量和平方和是否溢出，再统一写回；任何异常返回 0 且不改 q。
// 长间隔/单步旋转过大时 q 可能远超正常范围，旧实现用 32 位无符号数
// 直接累加平方和会回绕。正常分量的绝对值上限取 65535（约 2.0）。
static att_u8 euler_normalize(att_i32 q[4])
{
	att_u32 n2 = 0;
	att_u32 n, term, a;
	att_i32 out[4];
	att_u8 i;

	for (i = 0; i < 4; i++) {
		att_i32 v = q[i];

		if (v == (att_i32)0x80000000) {     // 最小值取绝对值仍溢出，状态已损坏
			return 0;
		}
		a = (v < 0) ? (att_u32)(-v) : (att_u32)v;
		if (a > 0xFFFFu) {                  // 超过 1.0 的两倍，不可能是正常姿态
			return 0;
		}
		term = a * a;
		if (n2 > 0xFFFFFFFFu - term) {      // 平方和会溢出 32 位，拒绝归一化
			return 0;
		}
		n2 += term;
	}

	n = euler_isqrt(n2);
	if (n == 0) {
		return 0;
	}
	for (i = 0; i < 4; i++) {
		out[i] = (att_i32)(((att_i32)q[i] * ATT_Q15_ONE) / (att_i32)n);
	}
	for (i = 0; i < 4; i++) {
		q[i] = out[i];
	}
	return 1;
}

//********************************************************************
// 对外接口
//********************************************************************
att_i32 Euler_GyroToQ10(att_i32 raw_lsb, att_i32 bias_q6, att_i32 *rem)
{
	// 原始计数先放大到 1/64 LSB，与实测零偏同单位相减，精度不会被整数 LSB 截掉。
	// 零偏例如 -74 表示 -74/64 = -1.15625 LSB。
	att_i32 delta_q6 = (raw_lsb << 6) - bias_q6;
	att_i32 total;
	att_i32 q10;

	// 陀螺灵敏度为 16.384 LSB/(°/s)，1 LSB ≈ 0.001064 rad/s；
	// 换到 1/64 LSB 后，每个计数约为 0.001064/64 rad/s。用 279/16384
	// 近似该比值（误差约 0.02%），结果以 1024 表示 1 rad/s。
	total = delta_q6 * 279 + *rem;

	// 余数补偿：total 的单位是 1/16384 rad/s 的中间计数，只取整数部分，
	// 小数留到下一拍。这样零速噪声不会被“总是朝零”的截断吃掉，
	// 静置偏航因此不会缓慢累积。
	q10 = total / 16384;              // 朝零截断，得到 1/1024 rad/s 计数
	*rem = total - q10 * 16384;       // 余数在 (-16384, 16384)

	return q10;
}

// 复位为单位四元数，并清空所有积分/余数/就绪标志。
// 上电、初始化失败或状态损坏时调用；复位后 ready=0，需要重新完成静止初始化。
void Euler_Reset(euler_q_t *m)
{
	m->q[0] = ATT_Q15_ONE;          // 单位四元数：姿态水平、偏航为 0
	m->q[1] = 0;
	m->q[2] = 0;
	m->q[3] = 0;
	m->gyro_prev[0] = 0;
	m->gyro_prev[1] = 0;
	m->gyro_prev[2] = 0;
	m->dq_rem[0] = 0;
	m->dq_rem[1] = 0;
	m->dq_rem[2] = 0;
	m->dq_rem[3] = 0;
	m->trap_rem[0] = 0;
	m->trap_rem[1] = 0;
	m->trap_rem[2] = 0;
	m->have_prev = 0;
	m->ready = 0;
	m->t_ms = 0;
}

// 用静止平均加速度初始化横滚/俯仰，偏航固定为 0。
//
// 静止时加速度计测得的是竖直向上的支撑比力，在机体 FRD 中可写为
// a=(sinθ, -sinφcosθ, -cosφcosθ)：
//   - θ 为绕 +Y（右翼）的俯仰角，抬头为正，sinθ=ax；
//   - φ 为绕 +X（机头）的横滚角，右侧下沉为正，
//     sinφ=-ay/cosθ，cosφ=-az/cosθ；
//   - 直接用半角公式构造四元数 q=qy(θ)⊗qx(φ)，避免先算欧拉角再转回
//     四元数时的奇点和大角度误差。
//
// 允许斜放/倒放启动：cosφ≈0（倒扣）时不用 sinφ/cosφ，而用
// sqrt((1-cosφ)/2) 求半角正弦，避免除零。
// 合加速度小于 0.3g（300mg）或归一化失败时返回 0，由调用者继续积累静止样本。
att_u8 Euler_InitFromAccel(euler_q_t *m, const att_i32 acc_mg[3], att_u32 t_ms)
{
	att_i32 ax, ay, az, n2, n;
	att_i32 sin_t, cos_t, sin_p, cos_p;
	att_i32 cth, sth, cph, sph;

	n2 = acc_mg[0] * acc_mg[0] + acc_mg[1] * acc_mg[1] + acc_mg[2] * acc_mg[2];
	n = (att_i32)euler_isqrt((att_u32)n2);
	if (n < 300) {                  // 小于 0.3g：读数不可信
		return 0;
	}

	// 归一化为方向余弦，32768 表示 1.0
	ax = (att_i32)(((att_i32)acc_mg[0] * ATT_Q15_ONE) / n);
	ay = (att_i32)(((att_i32)acc_mg[1] * ATT_Q15_ONE) / n);
	az = (att_i32)(((att_i32)acc_mg[2] * ATT_Q15_ONE) / n);

	// a = (sinθ, -sinφcosθ, -cosφcosθ)：θ 为俯仰、φ 为横滚
	sin_t = ax;                                                 // sinθ
	cos_t = (att_i32)euler_isqrt((att_u32)(ay * ay + az * az)); // cosθ
	if (cos_t < 1) {
		cos_t = 1;
	}
	sin_p = (att_i32)(((att_i32)(-ay) * ATT_Q15_ONE) / cos_t);  // sinφ
	cos_p = (att_i32)(((att_i32)(-az) * ATT_Q15_ONE) / cos_t);  // cosφ

	// 半角：cos(θ/2)=sqrt((1+cosθ)/2)，sin(θ/2)=sinθ/(2cos(θ/2))
	// 小角度时 1-cosθ 会相消放大误差，所以 sin 半角用 sin/2cos 计算
	cth = (att_i32)euler_isqrt((att_u32)((ATT_Q15_ONE + cos_t) * 16384));
	if (cth < 1) {
		cth = 1;
	}
	sth = (att_i32)(((att_i32)sin_t * 16384) / cth);

	cph = (att_i32)euler_isqrt((att_u32)((ATT_Q15_ONE + cos_p) * 16384));
	if (cph >= 16) {
		sph = (att_i32)(((att_i32)sin_p * 16384) / cph);
	} else {
		// 精确倒放（φ≈±180°）时 cos(φ/2)≈0，除法退化，
		// 改用 sqrt((1-cosφ)/2)；符号取 sinφ 的符号（sinφ≈0 时取正）
		sph = (att_i32)euler_isqrt((att_u32)((ATT_Q15_ONE - cos_p) * 16384));
		if (sin_p < 0) {
			sph = -sph;
		}
	}

	// q = qy(θ) ⊗ qx(φ)，偏航取 0
	m->q[0] = (att_i32)(((att_i32)cth * cph) >> 15);
	m->q[1] = (att_i32)(((att_i32)cth * sph) >> 15);
	m->q[2] = (att_i32)(((att_i32)sth * cph) >> 15);
	m->q[3] = (att_i32)(-(((att_i32)sth * sph) >> 15));

	if (!euler_normalize(m->q)) {
		Euler_Reset(m);             // 初始化值不可信：回到单位四元数并等待重试
		m->t_ms = t_ms;
		return 0;
	}

	m->gyro_prev[0] = 0;
	m->gyro_prev[1] = 0;
	m->gyro_prev[2] = 0;
	m->dq_rem[0] = 0;
	m->dq_rem[1] = 0;
	m->dq_rem[2] = 0;
	m->dq_rem[3] = 0;
	m->trap_rem[0] = 0;
	m->trap_rem[1] = 0;
	m->trap_rem[2] = 0;
	m->have_prev = 0;
	m->ready = 1;
	m->t_ms = t_ms;
	return 1;
}

// 单拍 Mahony 互补滤波更新。
//
// 执行顺序（与代码块一一对应）：
//   1) 输入合法性/长间隔检查；
//   2) 用当前 q 预测加速度计应测到的“竖直向上”比力方向；
//   3) 由加速度模长算信任权重 trust，决定本拍是否做加速度纠偏；
//   4) 陀螺梯形积分（相邻两拍平均），叠加比例纠偏；
//   5) 由 q̇=0.5·q⊗ω 乘 dt 得到 Δq；
//   6) 归一化；失败则恢复上一拍 q 并丢弃本拍端点。
//
// 为什么先积分再归一化：四元数对旋转是齐次的，归一化只去掉数值漂移；
// 若每步都归一化再积分也可以，但本实现把“积分余数”和“归一化”分开，
// 便于在异常时恢复上一拍有效状态。
//
// 返回 1 表示姿态已推进；返回 0 时调用者必须把本拍姿态视为无效，
// 不能继续用于控制输出。
att_u8 Euler_Update(euler_q_t *m, const att_i32 acc_mg[3], const att_i32 gyro_q10[3],
                    att_i32 dt_100us, att_u32 t_ms)
{
	att_i32 q0, q1, q2, q3;
	att_i32 vx, vy, vz;             // 预测的向上比力方向（机体 FRD，32768 表示 1.0）
	att_i32 ex = 0, ey = 0, ez = 0; // 叉积误差（32768 表示 1.0）
	att_i32 trust, kp = 0;
	att_i32 wx, wy, wz;             // 合成角速度，单位 rad/s（1024 表示 1 rad/s）
	att_i32 t0, t1, t2, t3;         // q⊗ω 中间量（放大 2^24 倍）
	att_u32 n2;
	att_i32 n;

	// 未完成静止初始化、或没有有效时间差时不推进姿态。
	// 控制层收到 0 会禁止本拍输出，而不是拿旧姿态继续控制。
	if (!m->ready || dt_100us <= 0) {
		return 0;
	}
	// 长间隔：线性化增量误差大，先丢弃这一步的积分端点，保持上一拍姿态
	if (dt_100us > C_ATT_MAX_UPDATE_DT_100US) {
		euler_abort_step(m, t_ms);
		return 0;
	}

	if (!euler_q_sane(m->q)) {
		euler_abort_step(m, t_ms);
		return 0;
	}
	q0 = m->q[0];
	q1 = m->q[1];
	q2 = m->q[2];
	q3 = m->q[3];

	// 预测静止时加速度计测到的竖直向上比力方向：v = R^T × (0,0,-1)，
	// 分量用 32768 表示 1.0。如果当前姿态正确，实测单位比力应等于 v；
	// 它与实测方向的叉积就是姿态误差。
	// 每项先移位再相减，避免 q 略大时中间和溢出。
	vx = ((q0 * q2) >> 14) - ((q1 * q3) >> 14);
	vy = -(((q0 * q1) >> 14) + ((q2 * q3) >> 14));
	vz = (((q1 * q1) >> 14) + ((q2 * q2) >> 14)) - ATT_Q15_ONE;

	// 加速度合模长；太小（自由落体）或太大（剧烈机动）时降低/跳过纠偏，
	// 但陀螺仍然继续积分。
	n2 = (att_u32)(acc_mg[0] * acc_mg[0] + acc_mg[1] * acc_mg[1] + acc_mg[2] * acc_mg[2]);
	n = (att_i32)euler_isqrt(n2);

	// 先按模长算纠偏权重：权重为 0（自由落体/剧烈运动）时跳过归一化与叉积，
	// 只保留陀螺积分，省掉每拍 3 次整数除法。
	// 0.85g..1.15g 完全信任；0.70..0.85 线性淡入；1.15..1.30 线性淡出；
	// 超出范围完全不信。这样剧烈机动/自由落体时不会被“假重力”拉歪姿态。
	trust = 0;
	if (n >= C_ATT_TRUST_FULL_LO_MG && n <= C_ATT_TRUST_FULL_HI_MG) {
		trust = ATT_Q15_ONE;
	} else if (n > C_ATT_TRUST_MIN_MG && n < C_ATT_TRUST_FULL_LO_MG) {
		trust = (att_i32)(((n - C_ATT_TRUST_MIN_MG) * ATT_Q15_ONE)
		                  / (C_ATT_TRUST_FULL_LO_MG - C_ATT_TRUST_MIN_MG));
	} else if (n > C_ATT_TRUST_FULL_HI_MG && n < C_ATT_TRUST_MAX_MG) {
		trust = (att_i32)(((C_ATT_TRUST_MAX_MG - n) * ATT_Q15_ONE)
		                  / (C_ATT_TRUST_MAX_MG - C_ATT_TRUST_FULL_HI_MG));
	}
	if (trust > 0) {
		att_i32 ax, ay, az;

		ax = (att_i32)(((att_i32)acc_mg[0] * ATT_Q15_ONE) / n);
		ay = (att_i32)(((att_i32)acc_mg[1] * ATT_Q15_ONE) / n);
		az = (att_i32)(((att_i32)acc_mg[2] * ATT_Q15_ONE) / n);

		// 误差 = 实测上方向 × 预测上方向
		ex = (att_i32)((((att_i32)ay * vz - (att_i32)az * vy)) >> 15);
		ey = (att_i32)((((att_i32)az * vx - (att_i32)ax * vz)) >> 15);
		ez = (att_i32)((((att_i32)ax * vy - (att_i32)ay * vx)) >> 15);
		kp = (att_i32)(((att_i32)C_MAHONY_KP_Q15 * trust) >> 15);
	}

	// 梯形积分：相邻两拍角速度取平均。
	// 比直接用当前拍矩形积分少半个采样周期的系统误差；第一拍没有上一拍，
	// 直接使用当前角速度并把 have_prev 置 1。
	if (m->have_prev) {
		// 相邻两拍取平均：余数累积，避免"0/-1 交替"这类输入的固定漂移
		wx = euler_avg2(&m->trap_rem[0], m->gyro_prev[0] + gyro_q10[0]);
		wy = euler_avg2(&m->trap_rem[1], m->gyro_prev[1] + gyro_q10[1]);
		wz = euler_avg2(&m->trap_rem[2], m->gyro_prev[2] + gyro_q10[2]);
	} else {
		wx = gyro_q10[0];
		wy = gyro_q10[1];
		wz = gyro_q10[2];
		m->have_prev = 1;
	}

	// 单步旋转过大：|ω|×dt 超过 1rad 时线性化四元数增量不可信，
	// 也容易把 q 推出正常范围（32768 表示 1.0）导致归一化平方和溢出；本拍直接失败。
	{
		att_i32 wmax = wx < 0 ? -wx : wx;
		att_i32 wa = wy < 0 ? -wy : wy;

		if (wa > wmax) wmax = wa;
		wa = wz < 0 ? -wz : wz;
		if (wa > wmax) wmax = wa;
		if ((att_i32)((att_u32)wmax * (att_u32)dt_100us)
			> C_ATT_MAX_STEP_Q10 * 10000) {
			euler_abort_step(m, t_ms);
			return 0;
		}
	}
	m->gyro_prev[0] = gyro_q10[0];
	m->gyro_prev[1] = gyro_q10[1];
	m->gyro_prev[2] = gyro_q10[2];

	// 叠加比例纠正：kp 已是“增益×信任权重”的比例值（32768 表示 1.0），
	// ex/ey/ez 是叉积误差（32768 表示 1.0 的正弦误差）。
	// 乘积右移 20 位后换算成角速度计数（1024 表示 1 rad/s），
	// 再与陀螺角速度相加。
	wx += euler_round_shift(kp * ex, 20);
	wy += euler_round_shift(kp * ey, 20);
	wz += euler_round_shift(kp * ez, 20);

	// q̇ = 0.5 × q ⊗ ω，用更新前的 q。
	// 展开式：
	//   t0 = -q1·wx - q2·wy - q3·wz
	//   t1 =  q0·wx + q2·wz - q3·wy
	//   t2 =  q0·wy - q1·wz + q3·wx
	//   t3 =  q0·wz + q1·wy - q2·wx
	// 每项乘积右移一位，相当于乘 0.5 并降低一位定标；用对称舍入，
	// 否则负角速度一侧会多积一点，方波/往复输入 60 秒后会累积成
	// 可见的偏航漂移。
	t0 = -euler_round_shift((att_i32)q1 * wx, 1) - euler_round_shift((att_i32)q2 * wy, 1)
	     - euler_round_shift((att_i32)q3 * wz, 1);
	t1 =  euler_round_shift((att_i32)q0 * wx, 1) + euler_round_shift((att_i32)q2 * wz, 1)
	     - euler_round_shift((att_i32)q3 * wy, 1);
	t2 =  euler_round_shift((att_i32)q0 * wy, 1) - euler_round_shift((att_i32)q1 * wz, 1)
	     + euler_round_shift((att_i32)q3 * wx, 1);
	t3 =  euler_round_shift((att_i32)q0 * wz, 1) + euler_round_shift((att_i32)q1 * wy, 1)
	     - euler_round_shift((att_i32)q2 * wx, 1);

	// Δq = t × dt / 1.024e7。t 把 q⊗ω 放大 2^24 倍，dt 以 100µs 计数；
	// 1.024e7 = 10000 × 1024，同时完成 0.1ms→s 的换算和降到四元数增量定标。
	// 整数除法会截断，余数累计到下一拍，避免缓慢旋转系统性偏慢。
	{
		att_i32 t[4];
		att_i32 qn[4];
		att_i32 k;

		t[0] = t0; t[1] = t1; t[2] = t2; t[3] = t3;
		qn[0] = q0; qn[1] = q1; qn[2] = q2; qn[3] = q3;
		for (k = 0; k < 4; k++) {
			// t 放大 2^24 倍，先对称舍入到 2^14 定标再乘 dt；
			// 被截掉的整数部分由 dq_rem 带到下一拍补偿。
			att_i32 num = euler_round_shift(t[k], 10) * dt_100us;
			att_i32 dq = num / 10000;
#if C_EULER_DIV_OPT
			// 商已求出，直接用商乘回求余，避免再做一次整数取模。
			// C 的有符号除法向零截断，这样得到的余数与原 % 同号且逐点相等。
			att_i32 rem = num - dq * 10000;
#else
			att_i32 rem = num % 10000;
#endif

			m->dq_rem[k] += rem;
			if (m->dq_rem[k] >= 10000) {
				dq += 1;
				m->dq_rem[k] -= 10000;
			} else if (m->dq_rem[k] <= -10000) {
				dq -= 1;
				m->dq_rem[k] += 10000;
			}
			m->q[k] = qn[k] + dq;
		}
	}

	if (!euler_normalize(m->q)) {
		// 归一化失败（平方和溢出/分量异常）：恢复上一拍四元数，
		// 丢弃本拍积分端点，返回失败让控制层禁止本拍输出。
		m->q[0] = q0;
		m->q[1] = q1;
		m->q[2] = q2;
		m->q[3] = q3;
		euler_abort_step(m, t_ms);
		return 0;
	}

	m->t_ms = t_ms;
	return 1;
}

#if C_ATT_KP_BENCH
// 带显式 Kp 的同款更新：台架在线对比固件用。增益 2.0/6.0/10.0
// 分别存为 65536/196608/327680（32768 表示 1.0）；
// 最大增益超过 16 位有符号范围，必须用 32 位参数保存。
att_u8 Euler_UpdateKp(euler_q_t *m, const att_i32 acc_mg[3], const att_i32 gyro_q10[3],
                      att_i32 dt_100us, att_u32 t_ms, att_i32 kp_q15)
{
	att_i32 q0, q1, q2, q3;
	att_i32 vx, vy, vz;             // 预测的向上比力方向（机体 FRD，32768 表示 1.0）
	att_i32 ex = 0, ey = 0, ez = 0; // 叉积误差（32768 表示 1.0）
	att_i32 trust, kp = 0;
	att_i32 wx, wy, wz;             // 合成角速度，单位 rad/s（1024 表示 1 rad/s）
	att_i32 t0, t1, t2, t3;         // q⊗ω 中间量（放大 2^24 倍）
	att_u32 n2;
	att_i32 n;

	// 未完成静止初始化、或没有有效时间差时不推进姿态。
	// 控制层收到 0 会禁止本拍输出，而不是拿旧姿态继续控制。
	if (!m->ready || dt_100us <= 0) {
		return 0;
	}
	// 长间隔：线性化增量误差大，先丢弃这一步的积分端点，保持上一拍姿态
	if (dt_100us > C_ATT_MAX_UPDATE_DT_100US) {
		euler_abort_step(m, t_ms);
		return 0;
	}

	if (!euler_q_sane(m->q)) {
		euler_abort_step(m, t_ms);
		return 0;
	}
	q0 = m->q[0];
	q1 = m->q[1];
	q2 = m->q[2];
	q3 = m->q[3];

	// 预测静止时加速度计测到的竖直向上比力方向：v = R^T × (0,0,-1)，
	// 分量用 32768 表示 1.0。如果当前姿态正确，实测单位比力应等于 v；
	// 它与实测方向的叉积就是姿态误差。
	// 每项先移位再相减，避免 q 略大时中间和溢出。
	vx = ((q0 * q2) >> 14) - ((q1 * q3) >> 14);
	vy = -(((q0 * q1) >> 14) + ((q2 * q3) >> 14));
	vz = (((q1 * q1) >> 14) + ((q2 * q2) >> 14)) - ATT_Q15_ONE;

	// 加速度合模长；太小（自由落体）或太大（剧烈机动）时降低/跳过纠偏，
	// 但陀螺仍然继续积分。
	n2 = (att_u32)(acc_mg[0] * acc_mg[0] + acc_mg[1] * acc_mg[1] + acc_mg[2] * acc_mg[2]);
	n = (att_i32)euler_isqrt(n2);

	// 先按模长算纠偏权重：权重为 0（自由落体/剧烈运动）时跳过归一化与叉积，
	// 只保留陀螺积分，省掉每拍 3 次整数除法。
	// 0.85g..1.15g 完全信任；0.70..0.85 线性淡入；1.15..1.30 线性淡出；
	// 超出范围完全不信。这样剧烈机动/自由落体时不会被“假重力”拉歪姿态。
	trust = 0;
	if (n >= C_ATT_TRUST_FULL_LO_MG && n <= C_ATT_TRUST_FULL_HI_MG) {
		trust = ATT_Q15_ONE;
	} else if (n > C_ATT_TRUST_MIN_MG && n < C_ATT_TRUST_FULL_LO_MG) {
		trust = (att_i32)(((n - C_ATT_TRUST_MIN_MG) * ATT_Q15_ONE)
		                  / (C_ATT_TRUST_FULL_LO_MG - C_ATT_TRUST_MIN_MG));
	} else if (n > C_ATT_TRUST_FULL_HI_MG && n < C_ATT_TRUST_MAX_MG) {
		trust = (att_i32)(((C_ATT_TRUST_MAX_MG - n) * ATT_Q15_ONE)
		                  / (C_ATT_TRUST_MAX_MG - C_ATT_TRUST_FULL_HI_MG));
	}
	if (trust > 0) {
		att_i32 ax, ay, az;

		ax = (att_i32)(((att_i32)acc_mg[0] * ATT_Q15_ONE) / n);
		ay = (att_i32)(((att_i32)acc_mg[1] * ATT_Q15_ONE) / n);
		az = (att_i32)(((att_i32)acc_mg[2] * ATT_Q15_ONE) / n);

		// 误差 = 实测上方向 × 预测上方向
		ex = (att_i32)((((att_i32)ay * vz - (att_i32)az * vy)) >> 15);
		ey = (att_i32)((((att_i32)az * vx - (att_i32)ax * vz)) >> 15);
		ez = (att_i32)((((att_i32)ax * vy - (att_i32)ay * vx)) >> 15);
		// 增益最大 327680（10.0），直接乘信任权重会超过 32 位。
		// 拆成高/低 15 位分别乘，再按 32768 表示 1.0 组合；
		// 结果仍不超过 327680。
		{
			att_u32 hi = (att_u32)kp_q15 >> 15;
			att_u32 lo = (att_u32)kp_q15 & 0x7FFFu;
			att_u32 lo_prod = lo * (att_u32)trust;

			kp = (att_i32)(hi * (att_u32)trust
						   + ((lo_prod + (1u << 14)) >> 15));
		}
	}

	// 梯形积分：相邻两拍角速度取平均。
	// 比直接用当前拍矩形积分少半个采样周期的系统误差；第一拍没有上一拍，
	// 直接使用当前角速度并把 have_prev 置 1。
	if (m->have_prev) {
		// 相邻两拍取平均：余数累积，避免"0/-1 交替"这类输入的固定漂移
		wx = euler_avg2(&m->trap_rem[0], m->gyro_prev[0] + gyro_q10[0]);
		wy = euler_avg2(&m->trap_rem[1], m->gyro_prev[1] + gyro_q10[1]);
		wz = euler_avg2(&m->trap_rem[2], m->gyro_prev[2] + gyro_q10[2]);
	} else {
		wx = gyro_q10[0];
		wy = gyro_q10[1];
		wz = gyro_q10[2];
		m->have_prev = 1;
	}

	// 单步旋转过大：|ω|×dt 超过 1rad 时线性化四元数增量不可信，
	// 也容易把 q 推出正常范围（32768 表示 1.0）导致归一化平方和溢出；本拍直接失败。
	{
		att_i32 wmax = wx < 0 ? -wx : wx;
		att_i32 wa = wy < 0 ? -wy : wy;

		if (wa > wmax) wmax = wa;
		wa = wz < 0 ? -wz : wz;
		if (wa > wmax) wmax = wa;
		if ((att_i32)((att_u32)wmax * (att_u32)dt_100us)
			> C_ATT_MAX_STEP_Q10 * 10000) {
			euler_abort_step(m, t_ms);
			return 0;
		}
	}
	m->gyro_prev[0] = gyro_q10[0];
	m->gyro_prev[1] = gyro_q10[1];
	m->gyro_prev[2] = gyro_q10[2];

	// 叠加比例纠正：kp 已是“增益×信任权重”的比例值（32768 表示 1.0），
	// ex/ey/ez 是叉积误差（32768 表示 1.0 的正弦误差）。
	// 乘积右移 20 位后换算成角速度计数（1024 表示 1 rad/s），
	// 再与陀螺角速度相加。
	// 有界 32 位无符号乘法 + 对称舍入；不再生成 64 位乘法。
	wx += euler_corr_q10(kp, ex);
	wy += euler_corr_q10(kp, ey);
	wz += euler_corr_q10(kp, ez);

	// q̇ = 0.5 × q ⊗ ω，用更新前的 q。
	// 展开式：
	//   t0 = -q1·wx - q2·wy - q3·wz
	//   t1 =  q0·wx + q2·wz - q3·wy
	//   t2 =  q0·wy - q1·wz + q3·wx
	//   t3 =  q0·wz + q1·wy - q2·wx
	// 每项乘积右移一位，相当于乘 0.5 并降低一位定标；用对称舍入，
	// 否则负角速度一侧会多积一点，方波/往复输入 60 秒后会累积成
	// 可见的偏航漂移。
	t0 = -euler_round_shift((att_i32)q1 * wx, 1) - euler_round_shift((att_i32)q2 * wy, 1)
	     - euler_round_shift((att_i32)q3 * wz, 1);
	t1 =  euler_round_shift((att_i32)q0 * wx, 1) + euler_round_shift((att_i32)q2 * wz, 1)
	     - euler_round_shift((att_i32)q3 * wy, 1);
	t2 =  euler_round_shift((att_i32)q0 * wy, 1) - euler_round_shift((att_i32)q1 * wz, 1)
	     + euler_round_shift((att_i32)q3 * wx, 1);
	t3 =  euler_round_shift((att_i32)q0 * wz, 1) + euler_round_shift((att_i32)q1 * wy, 1)
	     - euler_round_shift((att_i32)q2 * wx, 1);

	// Δq = t × dt / 1.024e7。t 把 q⊗ω 放大 2^24 倍，dt 以 100µs 计数；
	// 1.024e7 = 10000 × 1024，同时完成 0.1ms→s 的换算和降到四元数增量定标。
	// 整数除法会截断，余数累计到下一拍，避免缓慢旋转系统性偏慢。
	{
		att_i32 t[4];
		att_i32 qn[4];
		att_i32 k;

		t[0] = t0; t[1] = t1; t[2] = t2; t[3] = t3;
		qn[0] = q0; qn[1] = q1; qn[2] = q2; qn[3] = q3;
		for (k = 0; k < 4; k++) {
			// t 放大 2^24 倍，先对称舍入到 2^14 定标再乘 dt；
			// 被截掉的整数部分由 dq_rem 带到下一拍补偿。
			att_i32 num = euler_round_shift(t[k], 10) * dt_100us;
			att_i32 dq = num / 10000;
#if C_EULER_DIV_OPT
			// 商已求出，直接用商乘回求余，避免再做一次整数取模。
			// C 的有符号除法向零截断，这样得到的余数与原 % 同号且逐点相等。
			att_i32 rem = num - dq * 10000;
#else
			att_i32 rem = num % 10000;
#endif

			m->dq_rem[k] += rem;
			if (m->dq_rem[k] >= 10000) {
				dq += 1;
				m->dq_rem[k] -= 10000;
			} else if (m->dq_rem[k] <= -10000) {
				dq -= 1;
				m->dq_rem[k] += 10000;
			}
			m->q[k] = qn[k] + dq;
		}
	}

	if (!euler_normalize(m->q)) {
		// 归一化失败（平方和溢出/分量异常）：恢复上一拍四元数，
		// 丢弃本拍积分端点，返回失败让控制层禁止本拍输出。
		m->q[0] = q0;
		m->q[1] = q1;
		m->q[2] = q2;
		m->q[3] = q3;
		euler_abort_step(m, t_ms);
		return 0;
	}

	m->t_ms = t_ms;
	return 1;
}


#endif /* C_ATT_KP_BENCH */

// 静止判定：合加速度在 0.70g..1.30g、三轴角速度绝对值小于约 0.1rad/s、
// 相邻加速度样本变化小于 60mg。单拍满足只说明本拍可计入静止窗口；
// 调用者要求连续满足 500ms 才允许初始化姿态。
// 这样飞机放在桌上但有人碰、或正在缓慢转动时，不会用错误的比力方向初始化。
att_u8 Euler_IsStill(const att_i32 acc_mg[3], const att_i32 gyr_q10[3],
                     const att_i32 prev_acc[3], att_u8 have_prev)
{
	att_i32 n2;
	att_i32 lo = (att_i32)C_ATT_INIT_ACC_LO_MG;
	att_i32 hi = (att_i32)C_ATT_INIT_ACC_HI_MG;
	int i;

	n2 = acc_mg[0] * acc_mg[0] + acc_mg[1] * acc_mg[1] + acc_mg[2] * acc_mg[2];
	if (n2 < lo * lo || n2 > hi * hi) {
		return 0;                       // 模长不像静止
	}
	for (i = 0; i < 3; i++) {
		if (gyr_q10[i] > C_ATT_INIT_GYRO_MAX_Q10
		 || gyr_q10[i] < -C_ATT_INIT_GYRO_MAX_Q10) {
			return 0;                   // 还在转/晃
		}
		if (have_prev) {
			att_i32 d = acc_mg[i] - prev_acc[i];
			if (d > C_ATT_INIT_ACC_DEV_MG || d < -C_ATT_INIT_ACC_DEV_MG) {
				return 0;               // 相邻样本跳变
			}
		}
	}
	return 1;
}

// 只取偏航角，单位 0.01°；用于显示/日志或偏航杆锁存，控制内部仍用 q。
// 不计算横滚和俯仰，省掉每拍的开方。
att_i32 Euler_GetYawDeg100(const euler_q_t *m)
{
	att_i32 q0 = m->q[0], q1 = m->q[1], q2 = m->q[2], q3 = m->q[3];
	att_i32 r00, r10;

	r00 = ATT_Q15_ONE - (att_i32)((((att_i32)q2 * q2
								   + (att_i32)q3 * q3)) >> 14);
	r10 = (att_i32)((((att_i32)q1 * q2 + (att_i32)q0 * q3)) >> 14);
	return euler_atan2_deg100(r10, r00);
}

// 旋转矩阵 R（机体 FRD → 水平系 H）元素：
//   r00=1-2(q2²+q3²)，r10=2(q1q2+q0q3)，r20=2(q1q3-q0q2)
//   r21=2(q2q3+q0q1)，r22=1-2(q1²+q2²)
// 横滚=atan2(r21,r22)，俯仰=atan2(-r20,sqrt(1-r20²))，偏航=atan2(r10,r00)。
// 右侧下沉横滚为正、抬头俯仰为正、俯视顺时针偏航为正，单位 0.01°。
// 俯仰在 ±90° 附近本就奇异，显示值可能跳变，但 q 本身仍连续。
void Euler_GetEulerDeg100(const euler_q_t *m, att_i32 *roll, att_i32 *pitch, att_i32 *yaw)
{
	att_i32 q0 = m->q[0], q1 = m->q[1], q2 = m->q[2], q3 = m->q[3];
	att_i32 r00, r10, r20, r21, r22, root;

	// R（机体 FRD → 水平系），32768 表示 1.0
	r00 = ATT_Q15_ONE - (att_i32)((((att_i32)q2 * q2 + (att_i32)q3 * q3)) >> 14);
	r10 = (att_i32)((((att_i32)q1 * q2 + (att_i32)q0 * q3)) >> 14);
	r20 = (att_i32)((((att_i32)q1 * q3 - (att_i32)q0 * q2)) >> 14);
	r21 = (att_i32)((((att_i32)q2 * q3 + (att_i32)q0 * q1)) >> 14);
	r22 = ATT_Q15_ONE - (att_i32)((((att_i32)q1 * q1 + (att_i32)q2 * q2)) >> 14);

	if (roll) {
		*roll = euler_atan2_deg100(r21, r22);
	}
	if (pitch) {
		att_i32 r20c = r20;

		if (r20c > ATT_Q15_ONE) {           // 量化误差可能略超 1，先限幅
			r20c = ATT_Q15_ONE;
		} else if (r20c < -ATT_Q15_ONE) {
			r20c = -ATT_Q15_ONE;
		}
		root = (att_i32)euler_isqrt((att_u32)((att_i32)ATT_Q15_ONE * (att_i32)ATT_Q15_ONE
		                                     - r20c * r20c));
		*pitch = euler_atan2_deg100(-r20c, root);
	}
	if (yaw) {
		*yaw = euler_atan2_deg100(r10, r00);
	}
}
