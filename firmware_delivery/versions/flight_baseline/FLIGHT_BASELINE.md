# 机载飞控基线

这是当前唯一的机载飞控基线。标准飞控配置直接接入垂向估计和垂向控制，
不再使用 K3 版本开关。K3 只保留为遥控按键映射、操作说明和已有 UART
兼容字段（K6、k3_*）。

## 镜像

```text
firmware_delivery/versions/flight_baseline/Robin_24G_Car_Flash.bin
firmware_delivery/versions/flight_baseline/Robin_24G_Car_Flash.elf
firmware_delivery/versions/flight_baseline/Robin_24G_Car_Flash.map
```

- 烧录地址：`0x4000`
- BIN：34,036 字节，SHA256 `E54145F211ECAC593E19B8183908014D4C29FC4D7E5A5B7FFD1ABFE246CEB048`
- ELF：163,034 字节，SHA256 `2CB2E66432C87DAF764C8DDF7E944D1FA9C86E512995DAE79C5591C63A10AE66`
- map：148,043 字节，SHA256 `1A549D61AD5BE9FA7AA6603F3A00E88463B6180238EEF309D45955AA571236D9`

BIN 和 ELF 来自同一次 IoT Studio `Robin_24G_Car_Flash` Clean + Build；
map 由同一批对象和同一组链接参数重新链接生成，重新链接的 ELF 与正式
ELF 逐字节一致。

## 构建开关

```text
-DC_FLIGHT_CONTROL_EN=1
-DC_FLIGHT_BARO_EN=1
-DC_BARO_SAMPLE_HZ=64
-DC_BARO_OSR=8
-DC_BARO_TEMP_SAMPLE_HZ=1
-DC_BARO_TEMP_OSR=1
```

200 Hz 是 `FLIGHT_LOOP_HZ` 的运行频率，不再作为版本宏。IDE 工程仍为
`Robin_24G_Car_Flash`。

## 完整链路

```text
FlightLoop（200 Hz 调度）
  → BaroMeasure（64 Hz / OSR8 温补压力）
  → BaroHb（8 s 静置零点、未滤波 HB、样本间保持最近 HB）
  → BaroVerticalEstimate（200 Hz 每拍更新 5 Hz 高度低通，
      最近 130 个滤后高度点最小二乘拟合垂速）
  → VerticalControl（K3 按键接管；中位锁高/离中杆量控垂速）
  → MotorMixer → FlightSafety（急停/失联/姿态/上锁）
  → 四路 PWM
  → B6（温补压力、HB、时间戳、PWM）+ K6（闭环高度、垂速、
      目标垂速、修正、请求油门、PWM）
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

唯一入口：

```text
telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/FlightTuning.h
```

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

- B6 保留温补压力 `p_01pa`、`pressure_tick`、HB 和四路 PWM，字段顺序不变。
  B6 专用旧高度/垂速滤波已删除，`h_mm`/`vz_mm_s` 固定为 0 作为协议占位。
- K6 回传闭环高度 `k3_h_mm`、垂速 `k3_vz_mm_s`、目标垂速
  `k3_target_vz_up_mm_s`、修正 `k3_trim`、请求油门和四路 PWM。
- K6 的离中标志 `0x40` 允许与修正限幅、变化率、输出限幅和积分冻结
  标志组合；CSV 解析上限为 `0x7F`。
- 实时图用 K6 画闭环高度/垂速，用 B6 画 HB。
- COM14 采集：`python tools\uart_sensor_monitor.py --baro-comp --port COM14`。B6 提供温补压力和 HB，K6 提供闭环高度和垂速。

## 验证状态

| 项目 | 状态 |
|---|---|
| 主机关键回归 | 通过。覆盖 130 点就绪门槛、升降符号、中位输出不受杆量限幅、回中重锁、气压失效交回、失联/急停清零、B6/K6 混合 CSV 和界面数据源。 |
| IDE 构建 | 通过。IoT Studio `Robin_24G_Car_Flash` Clean + Build，0 error；5 个 warning 均来自既有驱动或未启用诊断路径。 |
| TC32 独立构建 | 通过。无参数 `python tools\build_tc32_flight.py` 按 TC32 工程默认配置构建；ELF 含 `BaroVerticalEstimate_Step` 和 `VerticalControl_Update`；BIN 34,036 字节，应用区余 11,020 字节；bss 末 `0x841CDA`，保留 600 字节栈后余 206 字节；SHA256 `AEF9976B30E085FF7FC4CC9597DED859AE4D308CBE159AE2F7D4B92F16197622`。与 IDE BIN 因链接路径/对象顺序不同而字节不同。 |
| 改参 Build | 通过。临时把高度截止改为 6 Hz、窗口改为 128 点，普通 Build 重编估计器并更新 BIN；恢复 5 Hz / 130 点后 BIN 回到本页 SHA。 |
| 应用区 | text 33,536；data 408；bss 2,150；BIN 34,036；BIN 末 `0xC4F4`；`0x4000` 起应用区剩余 11,020 字节。 |
| RAM | `_end_bss_ = 0x841CD6`；按链接脚本保留 600 字节栈后上限 `0x841DA8`，余 210 字节。 |
| 板测 | 待用户烧录 `0x4000` 后地面静止、抬放、回中和试飞验证。 |
