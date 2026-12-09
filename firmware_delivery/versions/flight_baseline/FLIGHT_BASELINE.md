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
- BIN：38,612 字节，SHA256 `04E30ED046DF43EDEA075D563F01EFCAB9E152B253227316E43A3DE18004CAF6`
- ELF：137,121 字节，SHA256 `B82F404E228C0E0DC452B75D727661D3E5ED987128E542FDD5684499FFE894A7`
- map：155,456 字节，SHA256 `E37AFB8350E1FBAB97344566BDB09EE5C3DFEB0F64D72E5A3139F6C5BFCAFC51`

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

## 总推力、K3 与四元数姿态外环

```text
手动/K3 杆量 → 总推力 T（Q16 N）
姿态估计 → q_des = q_yaw ⊗ q_pitch ⊗ q_roll
  → q_err = inverse(q_est) ⊗ q_des
  → 2×q_err 向量部 × 三轴独立 P + 偏航前馈
  → 目标角速度（Q10 rad/s）
  → 角速度 P → α（Q16）→ τ = diag(J)·α（Q20）
  → MotorMixer_AllocateThrust(T, τ)
  → 四路共同推力 T/4 + 力矩分量，逐路夹紧后开方
  → FlightSafety
```

- 手动油门：最低杆 T=0，中位 T=mg（model.h 质量和重力），最高杆
  T=4×PWM 上限对应总推力；以中位为节点分段线性，沿用现有油门校准
  和有效输入范围。
- 混控：正式入口接收总推力 T 和三轴目标力矩；四路共同 T/4，沿用
  十字机型力矩符号和每路推力边界。T≤0 时四路 PWM 直接写 0，姿态
  误差不产生输出；解锁门槛与最低杆停机分别处理。
- K3：杆感保持原样，中位锁高、离中控垂速（满杆上升 0.50 m/s、
  下降 0.25 m/s），保留高度 P、垂速 PI 和气压桨风补偿。K3 也走同一
  总推力接口；接管首拍继承上一控制拍实际请求的总推力，同一遥控包内
  改杆只改变目标垂速，不会造成首拍推力跳变。退出/气压失效从当前 K3
  总推力平滑回手动，首拍不重复叠加修正。
- K3 修正与积分限位统一使用正式推力映射：修正线性化基准 PWM 由
  当前总推力经 `T/4 → sqrt(T/(4K_F))` 反解，积分抗饱和边界取正式
  混控的 0/45/400 PWM；PWM 修正再经总推力反解回 Q8 等效油门。
  零推力时线性化增益用最小运行 PWM 兜底，但目标推力以当前基础推力
  为锚点做增量换算；修正输出 Q8 直接取整，不再每拍重复累加同一份
  小数余数，小正推力零误差时不产生往返量化漂移。
- 上锁期间持续清零推力继承状态；所有上锁路径（遥控上锁/急停、失联、
  指令超时、姿态更新失败、垂向计算之后才触发的故障上锁）都会复位 K3
  并丢弃锁存短按。解锁首拍和同一控制拍内的上锁/解锁沿同样处理，不
  存在“解锁即接管”或继承上锁前推力；解锁首拍四路强制为 0。
- 姿态外环：复用现有横滚/俯仰目标角度和偏航摇杆方向；q_err 取短路径
  （q_err 与 -q_err 同输出）。三轴独立增益：roll/pitch 1500/256≈5.859 s⁻¹，
  yaw 512/256=2.0 s⁻¹（台架初值）。
- 偏航采用 PX4 StickYaw 操纵逻辑：偏航杆非零时按杆量控制转速，每拍
  用当前估计偏航角构造 q_yaw，并解除固定航向；杆回中后的首个有效
  工作拍锁存该拍估计航向，之后持续保持，不追赶打杆期间少转的角度。
  锁定后受外扰仍由航向外环纠回锁定角；再打杆解除锁定。偏航杆世界
  竖直角速度投影到机体系后作为前馈；水平时直接产生 Z 轴目标角速度，
  倾斜时按姿态投影，回中后前馈归零。
- 零推力期间不建立新的回中锁定；恢复有效正推力后，若偏航杆已回中
  则锁存恢复时的估计航向。上锁、失联或姿态无效后重新建立参考时从
  当前估计航向开始；±180° 仍用四元数短路径处理。`yaw_tgt_deg100`
  与实际构造 q_yaw 的航向一致：打杆时为当拍估计航向，锁定后为锁存值。
- 沿用 Mahony Kp=0.5、现有角速度 P、惯量模型；保持取消 ±4/±3 rad/s
  硬限幅和固定轴优先权重。
- TC32 定点硬门禁：正式和独立构建 ELF 扫描 64 位乘/除/模运行库调用，
  发现 `__muldi3` 等立即失败；IoT Studio 普通构建把门禁放在生成 BIN
  之前，失败时删除并阻止生成可烧录文件。编译期常量折叠和正常 32 位
  除法不受影响。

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
  → MotorMixer_AllocateThrust（T/4 共同推力 + 力矩 → 独立夹紧 → 开方 PWM）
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
FLIGHT_ATT_KP_ROLL_Q8            1500（1500/256≈5.859 s⁻¹）
FLIGHT_ATT_KP_PITCH_Q8           1500（1500/256≈5.859 s⁻¹）
FLIGHT_ATT_KP_YAW_Q8             512（2.0 s⁻¹，台架初值）
FLIGHT_YAW_STICK_RATE_GAIN_Q10   3072（默认满杆 3 rad/s，可调高）
MOTOR_HOVER_THRUST_Q16           mg，Q16 N
MOTOR_TOTAL_MAX_Q16              4×PWM400 单路推力，Q16 N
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
- FTB 以 100 ms 周期回传台架控制量，末尾记录最近一次 K3 事件（接管、
  按键退出、气压失效退出、上锁退出）及事件前一拍/首拍请求总推力。
- FTA 与 FTB 从同一控制拍锁存，按四路实际 PWM 反算总推力 T 和三轴
  力矩 τ，记录与请求值的差额、碰 PWM 45/400 的电机位图、armed 和
  每路已分配推力估算；上锁停机不把四路 0 记为碰限。全部是模型估算。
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
| 端到端力矩/PWM | 通过。基础 PWM 190 是分配器直接输入（不是手动中位；手动中位 T=mg 对应约 176），零误差四路 190；仅俯仰 +1 rad/s 时 τ=+1134 Q20、前/后=199/181；-1 rad/s 时 τ=-1134 Q20、前/后=181/199。判据日志见 `RATE_MIXER_E2E.log`。 |
| 总推力/K3/四元数外环 | 通过。手动 T=0/mg/四路上限；中位无差动 176、满杆 400；零推力带姿态误差四路 0；K3 接管/回切首拍连续、同包改杆切入继承上一拍 T、最低杆下降、气压失效交回；上锁中位后低杆解锁与 K3 同包/分包同一控制拍均四路 0；K3 激活后姿态单拍失败（垂向计算后上锁）→ 下一拍最低杆解锁仍保持 K3 关闭且四路 0；−250 解锁边界和最低杆解锁后同拍中杆包首拍均四路 0；K3 低推力零误差及 −306/−300 小正推力往返量化 400 拍不漂移；纯 roll/pitch 正反和独立 Kp；偏航前馈水平/倾斜投影/回中；q 与 -q 等价、±180 跨界；偏航打杆固定估计航向且正负前馈正确，回中锁 56°、扰动到 61° 仍回 56°、再打杆解除，零推力不建立新锁定、恢复推力和重新解锁从当前估计航向锁存；q_yaw/q_des 与 FTB 日志航向一致。 |
| 台架 UART/ELF 门禁 | 通过。FTB 122 字节（上限约 195）、FTA 85 字节（上限约 146），均 <200；FTB/FTA 从同一控制拍锁存，UART 忙时 FTA 跨拍重试仍用锁存数据；上锁停机不记碰限；FTB 末尾含 K3 事件前一拍/首拍 T；FTA 含 armed、实际 T/τ、差额、碰限位图和每路推力估算；3987bb9 归档 ELF 被门禁拒绝，且 make 停止、不生成可烧录 BIN；IoT Studio 普通 Clean+Build 在生成 BIN 前自动执行门禁并通过，独立 TC32 ELF 通过。 |
| 惯量影响回归 | 通过。覆盖 `MODEL_INERTIA_ROLL_Q20=74` 后，同一角速度误差下真实 FlightLoop 的 left-right PWM 差动由 17 增至 34。 |
| TC32 独立构建 | 通过。无参数 `python tools\build_tc32_flight.py` 构建并执行 ELF 门禁；BIN 38,612 字节，应用区余 6,444；bss 末 `0x841D9A`，600 字节栈后余 14；SHA256 `D7F48B551185578916AA1E51E1CD3CB118B913EDD3C57B4A292F494189C2257D`。与 IDE BIN 因链接路径/对象顺序不同而字节不同。 |
| 应用区 | text 38,124；data 408；bss 2,334；BIN 38,612；BIN 末 `0xD6D4`；`0x4000` 起应用区剩余 6,444 字节。 |
| RAM | IDE `_end_bss_ = 0x841D8E`；保留 600 字节栈后上限 `0x841DA8`，余 26 字节。独立 TC32 bss 末 `0x841D9A`，余 14 字节。 |
| 定点与栈 | 力矩、总推力和开方不使用 64 位乘法；四元数乘法和三角函数同样走有界 32 位；K3 反解只用 32 位乘除。链接脚本保留 600 字节栈；bss 后空档 26 字节（独立构建 14 字节）。控制中断和调用链实际栈由板测复核。 |
| 调度预算 | 200 Hz 周期 5 ms。分配器为一次四路直接解算和三轴乘除，无两段区间搜索；TC32 实际耗时待板测。 |
| 板测 | 待用户烧录 `0x4000` 后地面静止、抬放、回中和试飞验证。 |
