# 机载飞控基线

这是当前唯一的机载飞控基线。标准飞控配置直接接入姿态物理控制链、
垂向估计、垂向控制和机载姿态遥测：姿态外环给出目标角速度，角速度 P 环
给出目标角加速度，再乘惯量得到目标力矩，最终在推力域分配成四路 PWM。
取零和 HB 换算之前仍会扣除桨风线性压力补偿。K3 只保留为遥控按键映射、
操作说明和已有 UART 兼容字段（K6、k3_*）。

## 镜像

```text
firmware_delivery/versions/flight_baseline/Robin_24G_Car_Flash.bin
firmware_delivery/versions/flight_baseline/Robin_24G_Car_Flash.elf
firmware_delivery/versions/flight_baseline/Robin_24G_Car_Flash.map
```

- 烧录地址：`0x4000`
- BIN：34,724 字节，SHA256 `B5F96618EE8FEAC3A825FC0B9930E024B9102293A2317AC8885A933309F955B6`
- ELF：164,318 字节，SHA256 `00717A2593FAE3C35F610CF9E939EB55833C178673D3764A6D9C0B91F2744CF3`
- map：150,820 字节，SHA256 `7C91A4A3EF16193C455E814124FE29316023BD5F77C785DFA35E192531375EF3`

BIN、ELF 和 map 来自同一次 IoT Studio `Robin_24G_Car_Flash`
Clean + Build。

## 构建开关

```text
-DC_FLIGHT_CONTROL_EN=1
-DC_FLIGHT_BARO_EN=1
-DC_BARO_SAMPLE_HZ=64
-DC_BARO_OSR=8
-DC_BARO_TEMP_SAMPLE_HZ=1
-DC_BARO_TEMP_OSR=1
```

桨风线性压力补偿和机载姿态遥测属于基线固定行为，不再作为独立构建
开关。200 Hz 是 `FLIGHT_LOOP_HZ` 的运行频率，不再作为版本宏。IDE 工程
仍为 `Robin_24G_Car_Flash`。

## 姿态控制与推力分配

```text
姿态估计 → 姿态外环目标角速度
  → 减去陀螺实测角速度
  → 三轴 P：roll 30 / pitch 18 / yaw 19 s⁻¹
  → α = Kp·eω（Q16 rad/s²）
  → τ = diag(J)·α（Q20 N·m）
  → MotorMixer_Allocate：b=K_F·u0²，
      r=τ_roll/(2·roll 力臂)，p=τ_pitch/(2·pitch 力臂)，
      y=τ_yaw/(4·κ)
  → 四路请求推力 [b+p−y, b−p−y, b+r+y, b−r+y]
  → 每路独立夹到 45..400 PWM 对应的推力边界，再开方
  → FlightSafety
```

- 基础 PWM `u0` 来自手动油门/K3 换算；176 PWM 只用于模型系数和增益初值。
- roll/pitch 目标角速度不再做 ±4 rad/s 硬限幅；姿态叉积乘外环增益后
  直接送入角速度环。yaw 目标不再做 ±3 rad/s 硬限幅，改为归一化杆量
  线性乘 `FLIGHT_YAW_STICK_RATE_GAIN_Q10`，默认 3072（满杆 3 rad/s）；
  提高增益后，超过 3 rad/s 的请求原样进入角速度环。
- 正常遥控 ±30° 目标倾角、RC 输入有效范围、IMU 异常保护和最终电机
  物理边界继续保留。
- 三轴不做优先级、统一缩放或补偿性重分配。四路独立夹紧，负推力请求
  先夹到物理下限再开方；单路或多路碰限后，实际总推力和力矩可能偏离
  请求。旧 `FLIGHT_RP_PRIORITY_Q15`、`s_rp/s_yaw` 和两段退让已删除。
- 本版同时纳入 Z 轴陀螺固定零偏 Q6=-251（装壳后停桨均值，约 -3.92 LSB）。

## 桨风线性压力补偿

- 输入：`FlightSafety_Apply` 之后的四路实际 PWM（LF/LB/RB/RF）。
- 公式：`ΔP = 0.062 × (pwm0 + pwm1 + pwm2 + pwm3) / 4`，单位 Pa。
- 定点：压力统一用 0.1 Pa，四路 PWM 和为 `sum` 时，
  `补偿计数 = (sum × 31 + 100) / 200`，四舍五入。
- 补偿在取零和 HB 换算之前应用；修正后的 HB 进入原有 5 Hz 高度低通
  和 130 点最小二乘垂速估计。
- 0/60/190/330 PWM 分别扣 0/37/118/205 个 0.1 Pa 计数
  （约 0/3.7/11.8/20.5 Pa）；四路不等时按实际平均计算。
- 同一 `seq`/`tick` 的重复压力样本只处理一次，不会重复扣补偿。
- 现有数据覆盖 0–330 PWM，高于 330 属于线性外推。

## 完整链路

```text
FlightLoop（200 Hz 调度）
  → BaroMeasure（64 Hz / OSR8 温补压力）
  → FlightSafety 实际四路 PWM 锁存
  → BaroPwmLinearComp（0.062 × PWM 均值 Pa）
  → BaroHb（8 s 静置零点、未滤波 HB、样本间保持最近 HB）
  → BaroVerticalEstimate（200 Hz 每拍更新 5 Hz 高度低通，
      最近 130 个滤后高度点最小二乘拟合垂速）
  → VerticalControl（K3 按键接管；中位锁高/离中杆量控垂速）
  → AttitudeControl / RateTorque（角速度环 → α → τ）
  → MotorMixer_Allocate（四路直接解算 → 独立夹紧 → 开方 PWM）
  → FlightSafety（急停/失联/姿态/上锁）
  → 四路 PWM
  → B6（温补原始压力、补偿后 HB、时间戳、PWM）+ K6（闭环高度、
      垂速、目标垂速、修正、请求油门、PWM）+ ATT（10 Hz 姿态四元数）
```

只有拟合窗口填满且压力样本未过期时，`BaroVerticalEstimate_GetControl`
才返回有效，`VerticalControl` 才允许接管。

## 控制参数

- 气压 64 Hz / OSR8，温度 1 Hz / OSR1；零点至少 8 s、32 个有效样本。
- 高度低通截止 5 Hz；垂速拟合 130 个 200 Hz 控制拍点。
- 中位死区 ±30 杆量；中位位置 P=0.15 s⁻¹（Q16 9830），位置环输出
  直接送入垂速环，不受升降杆量上限约束。
- 离中满杆上升 0.50 m/s、下降 0.25 m/s；这两个上限只用于离中分支。
- 共用垂速 PI：P=3 s⁻¹，I=0.10 s⁻²；积分约 4g 状态，最终 a_cmd 夹 2g。
- 修正变化率 1 个推力单位/拍；第二次按键或气压失效后 4 个/拍交回手动。
- 内部统一 NED（向下为正）；K6 输出前目标垂速转回向上为正。

## 调参位置

控制参数入口：

```text
telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/FlightTuning.h
```

姿态/角速度环：

```text
FLIGHT_ATT_KP_Q8                 1500（1500/256）
FLIGHT_YAW_STICK_RATE_GAIN_Q10   3072（默认满杆 3 rad/s，可调高）
FLIGHT_ALPHA_KP_ROLL_Q16         30 s⁻¹
FLIGHT_ALPHA_KP_PITCH_Q16        18 s⁻¹
FLIGHT_ALPHA_KP_YAW_Q16          19 s⁻¹
```

推力分配不再有轴优先级或退让参数；三轴目标力矩直接解算，四路各自
夹到电机运行边界。

机型物理参数唯一入口：

```text
telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/model.h
```

质量、悬停 PWM、三轴惯量、力臂、推力系数和反扭矩比都在这里定义。
“垂向估计与控制（唯一飞控链路）”区块集中保留：

```text
C_VERTICAL_HEIGHT_FC_HZ          高度截止频率，Hz
C_VERTICAL_VZ_WINDOW_POINTS      拟合点数
C_VERTICAL_STICK_VZ_UP_MM_S      离中满杆上升，mm/s
C_VERTICAL_STICK_VZ_DOWN_MM_S    离中满杆下降，mm/s
C_VERTICAL_STICK_CENTER_DEADBAND 中位死区，杆量
C_VERTICAL_HEIGHT_P_Q16          中位位置 P，Q16
C_VERTICAL_VZ_P                  垂速 P
C_VERTICAL_VZ_I_NUM / _DIV       垂速 I
```

截止频率按 Hz 填写。构建时 `tools/gen_vertical_alpha.py` 自动换算数字
−3 dB Q16 系数并写入 `flight/estimation/BaroVerticalAlpha.h`；IDE 的
`makefile.targets` 在 `FlightTuning.h` 变化后先重跑生成器，再重编飞控对象。

## 遥测与 CSV

- B6 的 `p_01pa` 保留芯片温补原始压力，HB 回传补偿后的值；字段顺序不变。
  B6 专用旧高度/垂速滤波已删除，`h_mm`/`vz_mm_s` 固定为 0 作为协议占位。
- K6 回传闭环高度 `k3_h_mm`、垂速 `k3_vz_mm_s`、目标垂速
  `k3_target_vz_up_mm_s`、修正 `k3_trim`、请求油门和四路 PWM。
- K6 的离中标志 `0x40` 允许与修正限幅、变化率、输出限幅和积分冻结
  标志组合；CSV 解析上限为 `0x7F`。
- ATT 以 10 Hz 回传飞控估计的四元数 `w/x/y/z`（Q15），与 B6/K6 共用串口。
- 实时图用 K6 画闭环高度/垂速，用 B6 画 HB，用 ATT 画姿态。
- COM14 采集：`python tools\uart_sensor_monitor.py --baro-comp --port COM14`。B6 提供温补原始压力和补偿后 HB，K6 提供闭环高度和垂速，ATT 提供姿态。

## 验证状态

| 项目 | 状态 |
|---|---|
| 主机关键回归 | 通过。覆盖 130 点就绪门槛、升降符号、中位输出不受杆量限幅、回中重锁、气压失效交回、失联/急停清零、B6/K6 混合 CSV 和界面数据源。 |
| 线性补偿回归 | 通过。覆盖 0/60/190/330 PWM（0/37/118/205 计数）、四路不等（60/190/330/0 = 90 计数）、HB 修正方向、重复样本不重复扣补偿、原始压力保留，以及补偿后 HB 进入高度和垂速估计链。 |
| 姿态遥测回归 | 通过。初始就绪前不发 ATT，UART 忙时不丢帧，解锁后按 100 ms 节奏发送，tick 回绕正确。 |
| IDE 构建 | 通过。IoT Studio `Robin_24G_Car_Flash` Clean + Build，0 error；6 个 warning 均来自既有驱动。 |
| 直接推力分配回归 | 通过。零力矩四路等于基础 PWM；三轴正负号；未碰限时四路逐路等于直接解算；负推力先夹到下限再开方；单路/多路各自独立截断；低高油门和基础 PWM 0/500；旧边界 235 PWM 仍不越界；未碰限 PWM 量化误差 ≤57 Q16（约 0.00087 N）；基础推力和开方使用 32 位运算。 |
| TC32 定点乘法 | 通过。`RateTorque_Update` 和 `MotorMixer_Allocate` 的源对象均无 `__muldi3` 引用；最终 IoT Studio 正式 ELF 不再包含 `__muldi3` 符号。 |
| 端到端力矩/PWM | 通过。基础 PWM 190、零误差四路 190；仅俯仰 +1 rad/s 时 τ=+1134 Q20、前/后=199/181；-1 rad/s 时 τ=-1134 Q20、前/后=181/199。判据日志见 `RATE_MIXER_E2E.log`。 |
| 目标角速度回归 | 通过。roll/pitch 目标 6000 Q10（>4 rad/s）不被夹紧；提高 yaw 摇杆增益到 4096 后满杆目标 4096 Q10（>3 rad/s）原样通过，中位为 0；±30° 目标倾角仍夹紧。 |
| 惯量影响回归 | 通过。覆盖 `MODEL_INERTIA_ROLL_Q20=74` 后，同一角速度误差下真实 FlightLoop 的 left-right PWM 差动由 17 增至 34。 |
| TC32 独立构建 | 通过。无参数 `python tools\build_tc32_flight.py` 构建；ELF 含 `RateTorque_Update` 和 `MotorMixer_Allocate`，不含旧 `RateControl`/`MotorMixer_Mix`；BIN 34,724 字节，应用区余 10,332；bss 末 `0x841CF6`，600 字节栈后余 178；SHA256 `6E01E3CE6716CDF8E9F5C0165398609740FEE6889C26C9C8F0FE991682C6FD72`。与 IDE BIN 因链接路径/对象顺序不同而字节不同。 |
| 应用区 | text 34,228；data 408；bss 2,178；BIN 34,724；BIN 末 `0xC7A4`；`0x4000` 起应用区剩余 10,332 字节。 |
| RAM | `_end_bss_ = 0x841CF2`；按链接脚本保留 600 字节栈后上限 `0x841DA8`，余 182 字节。 |
| 定点与栈 | `RateTorque_Update` 和 `MotorMixer_Allocate` 不使用 64 位乘法；角速度误差×Kp 和 J×α 用 16 位分段 32 位乘法，基础推力和开方也走 32 位。主机 `-fstack-usage` 估算 `MotorMixer_Allocate` 64 字节、`MotorMixer_Thrust` 4 字节，调用链约 68 字节，600 字节栈预留余约 532 字节。板测需复核中断和调用链实际栈。 |
| 调度预算 | 200 Hz 周期 5 ms。分配器为一次四路直接解算和三轴乘除，无两段区间搜索；TC32 实际耗时待板测。 |
| 板测 | 待用户烧录 `0x4000` 后地面静止、抬放、回中和试飞验证。 |
