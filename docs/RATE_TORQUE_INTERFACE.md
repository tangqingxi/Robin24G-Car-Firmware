# 角加速度、目标力矩与推力分配

当前正式基线只有一条驱动电机的路径：

```text
姿态估计 → 姿态外环目标角速度 → 减去陀螺实测角速度
→ 三轴 P 得到目标角加速度 α [rad/s²]
→ 三轴惯量乘 α 得到目标力矩 τ [N·m]
→ 推力域带优先权分配四路推力
→ 各路开方换算 PWM → FlightSafety
```

旧 `RateControl.corr` 并行运算、旧 PWM 差动混控及其死参数已移除。

## 数据流

```text
FlightLoop（200 Hz，同一拍、同一组角速度样本）
  → AttitudeControl.tgt_rate[3]（目标角速度，Q10 rad/s）
  → 与 ImuSample.gyro_q10[3]（实测角速度，Q10 rad/s）作差
  → RateTorque：α_cmd[3]（Q16 rad/s²）
  → RateTorque：τ_cmd[3]（Q20 N·m，主轴惯量解耦）
  → MotorMixer_Allocate：四路推力（Q16 N）→ 四路 PWM
  → FlightSafety → 实际 PWM

诊断读取：
  FlightLoop_GetRateTorqueDiag() 读取 α、τ 和参数来源标志。
```

## 单位与定点格式

| 量 | 符号 | 定点 | 1 LSB | 说明 |
|---|---|---|---|---|
| 角速度目标/实测 | ω | Q10 rad/s | 1/1024 rad/s ≈ 9.766e-4 | 姿态外环输出 |
| 角速度误差 | eω | Q10 rad/s | 同上 | eω = ω目标 − ω实测 |
| 角加速度增益 | Kp | Q16 1/s | 1/65536 s⁻¹ | roll 30 / pitch 18 / yaw 19 |
| 目标角加速度 | α_cmd | Q16 rad/s² | 1/65536 rad/s² ≈ 1.526e-5 | 不做硬限幅 |
| 转动惯量 | J | Q20 kg·m² | 1/1048576 kg·m² ≈ 9.537e-7 | 主轴对角惯量 |
| 目标力矩 | τ_cmd | Q20 N·m | 1/1048576 N·m ≈ 9.537e-7 | τ = diag(J)·α |
| 力臂 | arm | Q16 m | 1/65536 m ≈ 1.526e-5 | roll 0.040 m / pitch 0.048 m |
| 推力系数 | K_F | Q30 N/PWM² | 1/2³⁰ N/PWM² | 由质量、悬停 PWM 派生 |
| 单路推力 | F | Q16 N | 1/65536 N ≈ 1.526e-5 | 分配器中间量 |
| 输出 PWM | PWM | 整数 | 1 PWM | round(sqrt(F/K_F)) |

## 控制参数

`flight/FlightTuning.h`：

- 姿态外环 P：`FLIGHT_ATT_KP_Q8 = 1500`（1500/256 ≈ 5.86）。
- roll/pitch 目标角速度上限：`FLIGHT_RATE_LIMIT_Q10 = 4096`（±4 rad/s）。
- yaw 摇杆满量程：`FLIGHT_YAW_RATE_MAX_Q10 = 3072`（±3 rad/s）。
- 角速度 P：roll 30 s⁻¹、pitch 18 s⁻¹、yaw 19 s⁻¹，Q16。
  这些是在 176 PWM 附近贴近旧基线小信号响应的初值。
- 饱和优先权重：`FLIGHT_RP_PRIORITY_Q15 = 26214`（≈0.8）。
  0 表示 yaw 严格优先，32768 表示 roll/pitch 严格优先。

`flight/model.h` 是质量、参考悬停 PWM、三轴惯量、力臂、推力系数和
反扭矩比的唯一来源：

| 参数 | 宏 | 值 |
|---|---|---|
| 整机质量 | `MODEL_MASS_MG` | 42,100 mg（42.1 g） |
| roll 力臂 | `MODEL_ARM_ROLL_MM/Q16` | 40 mm / 2621 |
| pitch 力臂 | `MODEL_ARM_PITCH_MM/Q16` | 48 mm / 3146 |
| 悬停参考 | `MODEL_HOVER_PWM` | 176 PWM |
| roll 惯量 | `MODEL_INERTIA_ROLL_Q20` | 37（3.5e-5 kg·m²） |
| pitch 惯量 | `MODEL_INERTIA_PITCH_Q20` | 63（6.0e-5 kg·m²） |
| yaw 惯量 | `MODEL_INERTIA_YAW_Q20` | 94（9.0e-5 kg·m²） |
| 反扭矩比 | `MODEL_KAPPA_Q16` | 393（κ=0.006 N·m/N） |
| 推力系数 | `MODEL_K_PWM_Q30` | 3577（≈3.33e-6 N/PWM²） |
| 反扭矩系数 | `MODEL_K_TAU_Q40` | 21970（≈2.00e-8 N·m/PWM²） |

**参数来源：** 三轴惯量是模型估算值，κ 和 Kp 是参考初值；没有实机
称重、质心/转动惯量测量或桨-电机台架标定记录。`MODEL_INERTIA_CALIBRATED=0`、
`tau_calibrated=0` 只说明来源，不改变控制路径。

## 推力分配

基础 PWM `u0` 来自手动油门/K3 换算，`b = K_F × u0²`，总推力目标 `4b`。
176 PWM 只用于模型系数和增益初值，切入 K3 时使用实际基础 PWM。

```text
r = s_rp  × τ_roll  / (2 × roll 力臂)
p = s_rp  × τ_pitch / (2 × pitch 力臂)
y = s_yaw × τ_yaw   / (4 × κ)

front = b + p − y
rear  = b − p − y
left  = b + r + y
right = b − r + y
```

未饱和时 `s_rp = s_yaw = 1`，`w` 不参与计算。饱和时从 `(1,1)` 沿预设
路径退让：

```text
s_rp  = max(0, 1 − (1 − w) × t)
s_yaw = max(0, 1 − w × t)
```

`w = 0.8` 时 yaw 的下降速度是 roll/pitch 的 4 倍；`w = 1` 时先减 yaw，
yaw 到零后才减 roll/pitch；`w = 0` 时顺序相反。

实现为最多两条线段：第一段从 `(1,1)` 到任一比例首次到零的点，第二段从
该点到 `(0,0)`。每段令 `u∈[0,1]`，四路推力都是 `u` 的线性函数；逐路从
推力上下限求 `u` 的可行区间，取四路交集。先查第一段，有交集就取最早
可行点；第一段无解才查第二段。斜率为零、正、负都按区间处理，不只检查
两个端点。执行次数固定，不使用浮点多边形求解。最后每路按
`PWM = round(sqrt(F/K_F))` 换算，保留 front/rear/left/right 通道映射。

## 定点位宽与舍入

- `err_Q10 × Kp_Q16` 和 `J_Q20 × α_Q16` 使用 `long long` 乘积，避免 32 位溢出。
- 力矩到推力前先把 τ 限到 `MOTOR_TAU_LIMIT_Q20`（约 0.19 N·m，远高于
  四电机物理可达力矩），保证 `τ×2048` 在 32 位内，除法使用 32 位。
- 两段退让的 `u` 边界只做 16 次定长 Q15 移位减法，不调用 64 位除法
  运行库（TC32 无 `__divdi3`）。下界用长除法余数做真正向上取整，上界
  向下取整；插值后按实际定点 `s` 重算四路推力，末端夹紧只作量化保护。
- 右移前加半个 LSB，按远离零方向四舍五入；负数先取绝对值再还原符号。
- PWM 用整数开方，并比较 `2×value` 与 `res²+(res+1)²` 做最近整数舍入。
- 取整前四路推力之和严格等于 `4b`；PWM 量化误差由回归报告。

## 读取接口

```c
s32 alpha_cmd[3];      // Q16 rad/s²
s32 tau_cmd[3];        // Q20 N·m
unsigned char tau_calibrated;
FlightLoop_GetRateTorqueDiag(alpha_cmd, tau_cmd, &tau_calibrated);
```

该接口只读取当前控制拍结果，不改变 PWM、K3、压力补偿或姿态遥测。

## 回归覆盖

- 零力矩时四路等于基础 PWM。
- roll/pitch/yaw 三轴正负方向。
- 未饱和时 `w` 不影响输出；饱和时 `w=0/0.5/0.8/1` 按固定退让路径变化。
- 覆盖第一段中间可行、第一段无解转第二段，以及斜率为零/正/负的区间。
- 高低油门、电机上下界、取整前总推力守恒、开方取整和量化误差。
- 真实 FlightLoop 中改变 model.h 的 roll 惯量，同一角速度误差下实际
  PWM 差动随之改变。
- 失联/急停后四路 PWM 清零。

## 下一步

后续用实机称重、转动惯量测量、力臂/推力曲线和反扭矩台架数据替换模型
估算值，并完成板测时序与飞行验证。
