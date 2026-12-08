# 定点到 float SI 迁移对照

本文件记录 `adaca80` 的历史接口和后续迁移到单精度 float、SI 单位的换算。
迁移期间寄存器、原始计数、遥控包、32 位 tick 和最终 PWM 保持原格式。

> 当前正式控制已改为三轴直接推力分配并取消目标角速度硬限幅；本文件仅作
> 历史迁移对照，`FLIGHT_RATE_LIMIT_Q10` 等旧宏已不存在，参数以
> `docs/RATE_TORQUE_INTERFACE.md` 为准。

## 坐标与时间

- 机体系：FRD，`+X` 前、`+Y` 右、`+Z` 下。
- 世界系：NED，`+X` 北、`+Y` 东、`+Z` 下。
- 当前四元数 `q=[w,x,y,z]` 表示机体 FRD 到上电水平系 H 的旋转；H 的 Z 轴向下，偏航上电置 0。迁移后保持同一旋转方向，但按 NED 命名。
- 静止正放时 FRD 加速度约为 `(0,0,-1g)`；SI 加速度的 Z 轴向下为正。
- 当前时间基准为 24 MHz 系统 tick。
- 32 位 tick 先做无符号差值：

```c
u32 dt = now - prev;
```

再转秒：

```c
float dt_s = (float)dt / 24000000.0f;
```

回绕由无符号减法处理，不能先转有符号。

## 接口与换算

| 接口/数据 | 当前格式 | SI/float 目标 | 换算 |
|---|---|---|---|
| `ImuSample.acc_mg[3]` | 校准后 mg | `float acc_mps2[3]` | `mg * 0.001f * 9.80665f` |
| 原始加速度计数 | `s16 raw_acc[3]` | 保留 | 校准公式不变，输出 mg 后再转 SI |
| 加速度低通 | Q 格式 mg | `float acc_lpf_mps2[3]` | 先转 m/s² 后做一阶低通 |
| `ImuSample.gyro_q10[3]` | Q10 rad/s | `float gyro_rad_s[3]` | `q10 / 1024.0f` |
| 陀螺原始计数 | LSB，扣零偏 | 保留原始层 | 当前 `Euler_GyroToQ10` 定点换算保持到迁移层 |
| `ImuSample.tick` | 32 位 tick | `uint32_t tick` + `float sample_time_s` | 无符号差值后 `/24000000.0f` |
| `ImuSample.dt_ticks` | 系统 tick | `float dt_s` | `dt_ticks / 24000000.0f` |
| `ImuSample.valid` | `u8` | `bool` | 0/1，含义不变 |
| 四元数 `q[4]` | Q15 | `float q[4]` | `q_i / 32768.0f` |
| 四元数模长/归一化 | 整数平方和/开方 | `sqrtf(q0²+q1²+q2²+q3²)` | 迁移后使用 float 平方根 |
| 角度 `deg100` | 0.01° | `float angle_rad` | `deg100 * 0.01f * π/180` |
| `BaroMeasureSample.pressure_01pa` | 0.1 Pa | `float pressure_pa` | `/ 10.0f` |
| 气压采样时刻 `tick` | 32 位 tick | `uint32_t tick` | 采样有效时间，差值用无符号 |
| 气压有效标志 | `sequence`/读取成功 | `bool valid` | 成功发布后才有效 |
| 遥控 `cmd[4]` | ±307 无量纲整数 | `float stick[4]` | `/307.0f`，范围约 ±1 |
| 遥控原始包 | `0x0400..0x1C00` | 保留 | 解码边界不变 |
| `dt_100us` | 0.1 ms | `float dt_s` | `* 1e-4f` |
| 姿态输出 `tgt_rate[3]` | Q10 rad/s | `float target_rate_rad_s[3]` | `/1024.0f` |
| 角速度误差/校正 `corr[3]` | Q10 rad/s | `float correction_rad_s[3]` | `/1024.0f` |
| 混控 `thrust` | PWM 计数 60..340 | 保留 PWM 计数 | 最终硬件格式不变 |
| 混控 `corr_*` | Q10 | `float correction_rad_s` | `/1024.0f` |
| `MotorMixerOutput` | 四路 PWM | 保留 PWM 计数 | 最终写入硬件仍为整数 PWM |

## 当前定点参数

| 参数 | 当前值 | 物理含义 |
|---|---:|---|
| `FLIGHT_KP_Q8` | 64 | 横滚/俯仰角速度 P = 64/256 = **0.25f** |
| `FLIGHT_YAW_KP_Q8` | 512 | 偏航角速度 P = 512/256 = **2.0f** |
| `FLIGHT_ATT_KP_Q8` | 1500 | 姿态外环 P = 1500/256 ≈ 5.859375 |
| `FLIGHT_RATE_LIMIT_Q10` | 4096 | 4 rad/s |
| `FLIGHT_CORR_LIMIT_Q10` | 4096 | 4 rad/s |
| `MOTOR_ROLL_DIFF_GAIN_Q16` | 2880 | 横滚 Q10 → PWM 差动 |
| `MOTOR_PITCH_DIFF_GAIN_Q16` | 2400 | 俯仰 Q10 → PWM 差动 |
| `MOTOR_YAW_DIFF_GAIN_Q16` | 1920 | 偏航 Q10 → PWM 差动 |
| `MOTOR_DIFF_LIMIT` | 160 | 单轴 PWM 差动限幅 |
| `MOTOR_PWM_MIN_RUN` / `MOTOR_PWM_MAX` | 45 / 400 | 最终 PWM 限幅 |

## P 与混控对应

角速度内环：

```text
roll  P = 0.25f
pitch P = 0.25f
yaw   P = 2.0f
```

姿态外环：

```text
P_att = 1500 / 256 = 5.859375f
```

混控映射保持：

```text
thrust = 190 + clamp(fb, ±307) * 140 / 307
thrust = clamp(thrust, 60, 340)

dr = roll_q10  * 2880 / 65536
dp = pitch_q10 * 2400 / 65536
dy = yaw_q10   * 1920 / 65536

front = thrust + dp - dy
rear  = thrust - dp - dy
left  = thrust + dr + dy
right = thrust - dr + dy
```

- `dr/dp/dy` 先限幅到 ±160；
- 统一 `scale` 限幅到 0..256，保持四路差动比例；
- 最终四路逐路限幅到 45..400；
- 电机顺序保持 front、rear、left、right；
- 整数除法/右移的取整方向和负值处理在迁移时用 float 显式复现，不能直接改成四舍五入。

## 有效性和时间戳

- IMU 只有 `ImuSample.valid != 0` 才进入姿态估计。
- 姿态初始化成功的那一拍 `ready=1`，但本拍 `Update()` 返回 0。
- 只有 `AttitudeEstimate_Update()` 返回 1 才调用 `FlightSafety_NoteAttitude()`。
- 气压样本只有成功发布后 `sequence` 才递增；读取失败保留上一个有效样本的旧规则不变。
- 所有 `tick` 比较都用无符号差值；跨回绕的样本必须仍得到正的时间间隔。

## 迁移顺序

1. IMU 校准与低通；
2. 气压温补；
3. 姿态估计；
4. 姿态/角速度控制；
5. 混控。

本文件只定义接口和换算；本轮不改变飞行逻辑。

## 混控参考结果

现有 C 实现使用 32 位整数算术右移，负数按向下取整，不应改成截断向零。

测试输入：

```text
fb = 307
corr_roll = 512
corr_pitch = -256
corr_yaw = 1024
```

C 实现输出：

```text
thrust = 330
dr = 22
dp = -10
dy = 30
front, rear, left, right = 290, 310, 382, 338
```

负输入：

```text
fb = -307
corr_roll = -512
corr_pitch = 256
corr_yaw = -1024
```

输出：

```text
thrust = 60
front, rear, left, right = 70, 66, 45, 59
```

中立输入：

```text
fb = 0, corr = 0,0,0
front, rear, left, right = 190, 190, 190, 190
```

因此迁移到 float 时必须显式复现：

- 负数右移的向下取整；
- 统一 scale 的整数顺序；
- 最终 PWM 限幅；
- 电机顺序 front、rear、left、right。

## 坐标系补充

- 世界系固定为 NED，向下为正。
- 当前六轴姿态的水平航向以开机时机头方向为零，偏航从 0 开始。
- 当前四元数表示 FRD 到该水平系的旋转；迁移到 float 后保留该旋转和初始化约定。
## 混控 C 实现核对

```powershell
$control = 'telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car\flight\control'
gcc -std=c99 -O2 -I $control `
  tools\regression\test_mixer_reference.c `
  (Join-Path $control 'MotorMixer.c') `
  -o E:\tmp\mixer_test.exe
E:\tmp\mixer_test.exe
```

结果：

```text
PASS mixer reference: positive/negative/neutral
```
