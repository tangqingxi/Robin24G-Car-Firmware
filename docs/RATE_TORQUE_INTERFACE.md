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
- roll/pitch 目标角速度不做硬限幅，外环叉积乘增益后直接送入角速度环。
- yaw 摇杆增益：`FLIGHT_YAW_STICK_RATE_GAIN_Q10 = 3072`（默认满杆 3 rad/s）；
  提高增益后，超过 3 rad/s 的请求原样进入角速度环。
- 角速度 P：roll 30 s⁻¹、pitch 18 s⁻¹、yaw 19 s⁻¹，Q16。
  这些是在 176 PWM 附近贴近旧基线小信号响应的初值。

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

正式入口直接接收总推力 `T`（Q16 N）和三轴目标力矩；手动油门与 K3
都先换算成 `T`，四路共同推力 `b = T/4`。`T≤0` 时四路 PWM 直接写 0。
手动映射以中位 `mg` 为节点分段线性；176 PWM 只用于模型系数和增益初值。
K3 的修正线性化和积分抗饱和也通过同一 `T → T/4 → sqrt(T/(4K_F))`
映射取 PWM，不再使用旧油门→PWM 曲线。

```text
r = τ_roll  / (2 × roll 力臂)
p = τ_pitch / (2 × pitch 力臂)
y = τ_yaw   / (4 × κ)

front = b + p − y
rear  = b − p − y
left  = b + r + y
right = b − r + y
```

三轴不做优先级、统一缩放或补偿性重分配。每路请求推力独立夹到电机
运行推力范围 `[MOTOR_THRUST_MIN_Q16, MOTOR_THRUST_MAX_Q16]`，负推力
先夹到物理下限，再按 `PWM = round(sqrt(F/K_F))` 换算，保留
front/rear/left/right 通道映射。单路或多路碰限时，实际总推力和力矩
可能偏离请求，这是本版的明确取舍。

## 定点位宽与舍入

- `err_Q10 × Kp_Q16` 和 `J_Q20 × α_Q16` 用 16 位分段的有界 32 位
  无符号乘法拼出 `(a×b)>>10/16`，并饱和到 s32；不使用 `long long`，
  不调用 SDK 的 `__muldi3`。
- 力矩到推力前先把 τ 限到 `MOTOR_TAU_LIMIT_Q20`（约 0.19 N·m，远高于
  四电机物理可达力矩），保证 `τ×2048` 在 32 位内，除法使用 32 位。
- 分配器不使用 64 位除法/乘法运行库；共同推力 `T/4`、单路推力
  `K_F×PWM²`（K_PWM≈3577、PWM≤400）和力矩/推力到 PWM² 都用 32 位。
  四路请求推力分别夹紧后再开方。
- 右移前加半个 LSB，按远离零方向四舍五入；负数先取绝对值再还原符号。
- PWM 用整数开方，并比较 `2×value` 与 `res²+(res+1)²` 做最近整数舍入；比较量在 32 位内。
- 四路请求推力之和严格等于 `4b`；碰限后实际总推力由各路截断结果决定，
  可能偏离 `4b`。未碰限 PWM 量化误差由回归报告。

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
- 未碰限时四路逐路等于直接解算结果；负推力请求先夹下限。
- 单路、多路碰限时各自独立截断，不改变其它未碰限通道。
- 高低油门、基础 PWM 上下限、旧 235 PWM 边界、开方取整和量化误差。
- 端到端：基础 PWM 190、零误差四路 190；俯仰 +1 rad/s → τ=+1134 Q20、
  前/后 199/181；-1 rad/s → 181/199。
- roll/pitch 目标可超过 ±4 rad/s；提高 yaw 增益后目标可超过 ±3 rad/s，
  中位仍为零。
- 真实 FlightLoop 中改变 model.h 的 roll 惯量，同一角速度误差下实际
  PWM 差动随之改变。
- 失联/急停后四路 PWM 清零。

## 下一步

后续用实机称重、转动惯量测量、力臂/推力曲线和反扭矩台架数据替换模型
估算值，并完成板测时序与飞行验证。
