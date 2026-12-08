# 角加速度与目标力矩接口（第一版）

本文记录当前机载飞控基线新增的“角速度环 → 目标角加速度 → 目标力矩”
物理接口。该接口只负责计算和诊断，**尚未接入电机分配**；现有
`RateControl → MotorMixer` 的 PWM 输出路径保持不变。

## 数据流

```text
FlightLoop（200 Hz，同一拍、同一组角速度样本）
  → AttitudeControl.tgt_rate[3]（目标角速度，Q10 rad/s）
  → 与 ImuSample.gyro_q10[3]（实测角速度，Q10 rad/s）作差
  → RateTorque：α_cmd[3]（Q16 rad/s²）
  → RateTorque：τ_cmd[3]（Q20 N·m，主轴惯量解耦）
  → FlightLoop_GetRateTorqueDiag()（诊断读取，不改变控制）

原飞行路径：
  RateControl.corr[3]（Q10，旧增益）
  → MotorMixer → FlightSafety → 四路 PWM
```

`RateTorque_Update` 在 `RateControl_Update` 之后调用，使用同一拍的
`s_fl.attc.tgt_rate` 和 `s_fl.rate`，因此 α/τ 与实际纠偏路径严格对齐。

## 单位与定点格式

| 量 | 符号 | 定点 | 1 LSB | 说明 |
|---|---|---|---|---|
| 角速度目标/实测 | ω | Q10 rad/s | 1/1024 rad/s ≈ 9.766e-4 | 沿用原 RateControl |
| 角速度误差 | eω | Q10 rad/s | 同上 | eω = ω目标 − ω实测 |
| 角加速度增益 | Kp | Q16 1/s | 1/65536 s⁻¹ | 新独立增益，不替换旧纠偏增益 |
| 目标角加速度 | α_cmd | Q16 rad/s² | 1/65536 rad/s² ≈ 1.526e-5 | 限幅 ±32 rad/s² |
| 转动惯量 | Ixx/Iyy/Izz | Q20 kg·m² | 1/1048576 kg·m² ≈ 9.537e-7 | 主轴对角惯量 |
| 目标力矩 | τ_cmd | Q20 N·m | 1/1048576 N·m ≈ 9.537e-7 | 第一版 τ = diag(J)·α |

角加速度限幅宏为 `FLIGHT_ALPHA_LIMIT_Q16`，当前取 ±32 rad/s²；限幅在
角加速度域完成，单位明确为 rad/s²，并与原角速度限幅 ±4 rad/s 相互独立。

## 参数来源

PID 增益和角加速度限幅留在 `flight/FlightTuning.h`：

- `FLIGHT_ALPHA_KP_ROLL_Q16 = 4 × 65536`（4 1/s）
- `FLIGHT_ALPHA_KP_PITCH_Q16 = 4 × 65536`（4 1/s）
- `FLIGHT_ALPHA_KP_YAW_Q16 = 2 × 65536`（2 1/s）
- `FLIGHT_ALPHA_LIMIT_Q16 = 32 × 65536`（±32 rad/s²）

机型物理参数的唯一来源是 `flight/model.h`：

| 参数 | 宏 | 值 | 实际引用位置 |
|---|---|---|---|
| 整机质量 | `MODEL_MASS_MG` | 42,100 mg（42.1 g） | `model.h` 内派生 `MODEL_K_PWM_Q30` / `MODEL_K_TAU_Q40` |
| roll 力臂 | `MODEL_ARM_ROLL_MM` | 40 mm（0.040 m） | `MotorMixer.h` 的 pitch 系数换算 |
| pitch 力臂 | `MODEL_ARM_PITCH_MM` | 48 mm（0.048 m） | `MotorMixer.h` 的 pitch 系数换算 |
| 悬停参考 | `MODEL_HOVER_PWM` | 176 PWM（旧 K3 候选设定） | `model.h` 内派生 `MODEL_K_PWM_Q30` |
| roll 惯量 | `MODEL_INERTIA_ROLL_Q20` | 37（3.5e-5 kg·m²，模型估算） | `RateTorque.c` 的 τ roll 轴 |
| pitch 惯量 | `MODEL_INERTIA_PITCH_Q20` | 63（6.0e-5 kg·m²，模型估算） | `RateTorque.c` 的 τ pitch 轴 |
| yaw 惯量 | `MODEL_INERTIA_YAW_Q20` | 94（9.0e-5 kg·m²，模型估算） | `RateTorque.c` 的 τ yaw 轴 |
| 反扭矩比 | `MODEL_KAPPA_Q16` | 393（κ=0.006 N·m/N，参考初值） | `model.h` 内派生 `MODEL_K_TAU_Q40` |
| 升力系数 | `MODEL_K_PWM_Q30` | 3577（≈3.33e-6 N/PWM²） | 由质量、重力和悬停 PWM 自动派生 |
| 反扭矩系数 | `MODEL_K_TAU_Q40` | 21970（≈2.00e-8 N·m/PWM²） | 由 κ × k_pwm 自动派生 |
| pitch 混控系数 | `MOTOR_PITCH_DIFF_GAIN_Q16` | 2400 | `MotorMixer.h`，由 2880 × 40 ÷ 48 派生 |

**标定状态：实机惯量参数不齐全。** 三轴惯量是模型估算值，没有实机
称重、质心或转动惯量测量记录支撑；κ 和 Kp 同样是参考初值。
`MODEL_INERTIA_CALIBRATED=0`、`tau_calibrated=0` 明确标记力矩输出未标定，
数值只用于接口联调和主机回归，不能直接用于电机分配或飞行调参。

修改 `MODEL_MASS_MG` 或 `MODEL_HOVER_PWM` 后，`MODEL_K_PWM_Q30` 和
`MODEL_K_TAU_Q40` 由宏表达式自动更新；修改三轴惯量后，`RateTorque`
输出的 `tau_cmd` 随之变化。MotorMixer 的基础油门中位仍为 190 PWM，
悬停参考 176 PWM 只参与 k_pwm/k_tau 派生。

## 模型假设与边界

- 第一版只实现纯 P：α = Kp·eω；I/D 预留但未启用。
- 惯量按机体系主轴对角解耦：τ = diag(Ixx, Iyy, Izz)·α，忽略惯量积。
- τ 计算本身仍不含力臂、推力曲线、电机动态和桨叶损失；model.h 的
  力臂只用于 MotorMixer 系数换算，κ/k_pwm 只作派生和后续分配准备。
- τ 只作为目标力矩接口，不参与 `MotorMixer`，因此当前不改变四路 PWM。
- 惯量任一分量为 0 或负数时 `inertia_valid=0`，`tau_cmd` 全部清零；
  角加速度仍然计算，便于单独验证 α 链路。

## 定点位宽与舍入

- `err_Q10 × Kp_Q16` 和 `J_Q20 × α_Q16` 都可能超过 32 位，乘积统一用
  `long long`；工程内 `BaroFixed.c` 已有同类用法。
- 右移前加半个 LSB，按远离零方向四舍五入；负数先取绝对值再还原符号，
  不依赖负数算术右移的实现细节。
- α 先限幅再写回 `s32`；τ 结果再做一次 `s32` 饱和，避免极端占位参数
  造成实现相关的整数回绕。

## 读取接口

```c
s32 alpha_cmd[3];      // Q16 rad/s²
s32 tau_cmd[3];        // Q20 N·m
unsigned char inertia_valid;
unsigned char tau_calibrated;
FlightLoop_GetRateTorqueDiag(alpha_cmd, tau_cmd,
                             &inertia_valid, &tau_calibrated);
```

该接口只读取当前控制拍结果，不改变 PWM、K3、压力补偿或已有姿态遥测。

## 手算核对用例

取 model.h 默认惯量 J = diag(3.5e-5, 6.0e-5, 9.0e-5) kg·m²，
α = (5, −4, 0) rad/s²：

```text
τx = 3.5e-5 × 5  =  1.75e-4 N·m
τy = 6.0e-5 × −4 = −2.4e-4 N·m
τz = 9.0e-5 × 0  =  0 N·m
```

Q20 定点结果：`τ_cmd = (185, −252, 0)`。主机回归同时校验了这一用例、
三轴正负号、±32 rad/s² 限幅、三轴惯量不同、惯量缺失清零、半 LSB 舍入，
以及覆盖 `MODEL_INERTIA_ROLL_Q20` 后 τ 随模型参数变化。

## 下一步

后续根据实测力臂、推力曲线和反扭矩关系，把 `τ_cmd` 分配成四路电机
PWM 差动；在此之前，飞行输出继续使用原 `RateControl.corr` 路径。
