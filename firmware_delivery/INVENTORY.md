# 固件清单

本清单是人工阅读版；机器可读的路径、字节数和 SHA256 以
[manifest.json](manifest.json) 为准。入口见 [README.md](README.md)。

## 当前唯一机载飞控基线

| 项目 | 值 |
|---|---|
| 文件 | `versions/flight_baseline/Robin_24G_Car_Flash.bin` |
| 同次构建 | `Robin_24G_Car_Flash.elf`、`Robin_24G_Car_Flash.map` |
| 说明 | [FLIGHT_BASELINE.md](versions/flight_baseline/FLIGHT_BASELINE.md) |
| 构建开关 | `-DC_FLIGHT_CONTROL_EN=1 -DC_FLIGHT_BARO_EN=1 -DC_BARO_SAMPLE_HZ=64 -DC_BARO_OSR=8 -DC_BARO_TEMP_SAMPLE_HZ=1 -DC_BARO_TEMP_OSR=1`；线性补偿、姿态遥测和力矩驱动分配为基线固定行为，无额外开关 |
| 字节数 | BIN 36,612 / ELF 166,411 / map 151,119 |
| SHA256 | BIN `1FA0AF9BE32710C86AD5D12CCDEB062120D4487E0023BA3C9221CD8F3C0427A4`；ELF `367243FAE6A55C0A0CC3539E8E17C7C4080008484A4194A86D22397C31475096`；map `4EC4BE1AC1CC72F1B5E93A4B076D69138D194A06E2852E662D15FD0C0943016A` |
| 烧录地址 | `0x4000` |
| 反馈链 | 姿态：姿态估计 → 外环目标角速度 → 角速度 P → α → τ → 推力域固定权重退让分配 → 开方 PWM → FlightSafety。垂向：64 Hz 温补压力 → FlightSafety 实际 PWM → 线性补偿 → BaroHb 零点/HB → BaroVerticalEstimate → VerticalControl |
| 控制参数 | 姿态外环 P=1500/256；roll/pitch 目标角速度 ±4 rad/s，yaw ±3 rad/s；角速度 P=30/18/19 s⁻¹；饱和退让权重 26214（≈0.8）；中位死区 30；位置 P=0.15 s⁻¹；离中满杆上升 0.50 m/s、下降 0.25 m/s；共用垂速 P=3、I=0.10 s⁻²；积分约 4g 状态、a_cmd 2g；修正 1/拍、交回 4/拍、输出 ±1000 |
| 调参入口 | `flight/FlightTuning.h` 的姿态/角速度环与“垂向估计与控制”区块；机型物理参数在 `flight/model.h`；截止频率按 Hz 填写，构建自动生成 Q16 |
| 遥测 | B6 的 `p_01pa` 保留芯片温补原始压力，HB 回传补偿后值，另含时间戳和四路 PWM；K6 输出闭环高度、垂速、目标垂速、修正、请求油门、限幅标志和四路 PWM；ATT 以 10 Hz 输出 Q15 姿态四元数；K6 离中 0x40 可与其它限幅标志组合 |
| 主机回归 | 通过：130 点就绪门槛、升降符号、中位输出不受杆量限幅、回中重锁、气压失效交回、失联/急停清零、B6/K6 混合 CSV 和界面数据源 |
| Q15 边界修复 | 通过：下界用余数做真正向上取整；235 PWM、τ=[-1305,26894,-61834] 时开方前推力 34930 Q16，不再出现 34936 > 34932 |
| 目标力矩/分配回归 | 通过：零力矩四路等于基础 PWM；三轴正负号；w=0/0.5/0.8/1 固定退让；第一段中间可行、第一段无解转第二段；上下界命中、余数下界、高低油门、推力边界、取整前 4b 守恒；开方量化误差 57 Q16 |
| 惯量影响回归 | 通过：覆盖 roll 惯量为 74 Q20 后，同一角速度误差下真实 FlightLoop 的 left-right PWM 差动由 17 增至 34 |
| 线性补偿回归 | 通过：0/60/190/330 PWM 为 0/37/118/205 计数，四路 60/190/330/0 为 90 计数；HB 修正方向、重复样本不重复扣补偿、原始压力保留，补偿后 HB 进入高度/垂速估计链 |
| 姿态遥测回归 | 通过：就绪前不发 ATT，UART 忙时不丢帧，解锁后 100 ms 节奏，tick 回绕正确 |
| IDE 构建 | 通过：IoT Studio `Robin_24G_Car_Flash` Clean + Build，0 error；6 个 warning 均来自既有驱动。改参普通 Build 已验证能更新固件 |
| TC32 独立构建 | 通过：无参数 `python tools\build_tc32_flight.py` 构建；ELF 含 `RateTorque_Update` 和 `MotorMixer_Allocate`，不含旧 `RateControl`/`MotorMixer_Mix`；BIN 36,612 字节，应用区余 8,444；bss 末 `0x841CF6`，600 字节栈后余 178；SHA256 `8AD817787FDEBEFDEFBB360C5D7C7BC760DA235DA1F2F592FDAEE85D36ED3B5B`；与 IDE BIN 因链接路径/对象顺序不同而字节不同 |
| 应用区 | text 36,120；data 408；bss 2,178；BIN 末 `0xCF04`；`0x4000` 起应用区剩余 8,444 字节 |
| RAM | `_end_bss_ = 0x841CF2`；链接脚本按 600 字节栈预留，上限 `0x841DA8`，余 182 字节 |
| 定点与栈 | 分配器不使用 64 位除法；`u` 边界用 16 次定长 Q15 移位减法；主机 `-fstack-usage` 估算 `MotorMixer_Allocate` 128 字节、`motor_segment_interval` 80 字节，调用链约 208 字节，600 字节栈预留余约 392 字节 |
| 调度预算 | 200 Hz 周期 5 ms；主机 x86 实测分配器约 0.088 µs/次（仅量级参考）；TC32 实际耗时待板测；最坏为 2 段 × 4 路区间计算，执行次数固定 |
| 板测 | 待用户烧录 `0x4000` 后地面静止、抬放、回中和试飞验证 |


## 联合台架诊断固件

| 项目 | 值 |
|---|---|
| 文件 | `versions/yaw_bias_allocator_bench/Robin_24G_Car_Flash.bin` |
| 同次构建 | `versions/yaw_bias_allocator_bench/Robin_24G_Car_Flash.elf`、`.map` |
| 说明 | [YAW_BIAS_ALLOCATOR_BENCH.md](versions/yaw_bias_allocator_bench/YAW_BIAS_ALLOCATOR_BENCH.md) |
| 构建开关 | `-DC_YAW_BIAS_ALLOC_BENCH=1`；正式基线默认 0 |
| 字节数 | BIN 40,356 / ELF 140,800 / map 225,033 |
| SHA256 | BIN `1D9BB6FBCB0BF0A5DABEBC97A778BF30D5860FFA553E67E2C7631204A021FDF4`；ELF `F4827BF32271271A48EB18F18915ED8373580484FF9B969CEE8ACF82F9523374`；map `46D16A6CFA2628444E139188F5B7E6A47BEC85E1969FCC0DCABBA27B5E70655B` |
| 烧录地址 | `0x4000` |
| 构建 | TC32 独立构建；text 39,864；data 408；bss 2,342；应用区余 4,700；bss 末 `0x841D96`；600 字节栈预留后空档 18；UART 缓冲 152 字节 |
| 采集 | `python tools\uart_sensor_monitor.py --yaw-bench --port COM14`；CSV 默认 `data\logs\` |
| 验证 | 诊断全链、整拍计时、UART 忙累计最大值、重新解锁隔离、新旧 YBS/YBA 解析、诊断关闭正式路径通过；板测耗时和丢帧待测 |

## 辅助固件

| 用途 | 文件 | 适用设备 | 烧录地址 | 字节 | SHA256 |
|---|---|---|---|---:|---|
| 无 OTA bootloader | `auxiliary/Robin_24G_Bootloader_no_ota.bin` | Robin_24G Car 主板 | `0x0` | 6844 | `4BA1B269A24779D664360B1F405374975241E86E7D90291CB904EBB41D014096` |
| 遥控器恢复 | `auxiliary/Robin_24G_Remote_logkey.bin` | Robin_24G 遥控器 | `0x0` | 19880 | `C11CD83F5D19AFE5289DE60561A4D338B5290BB64974B407EA9C57596DE96F09` |
| 六轴校准维护 | `auxiliary/Robin_24G_Car_maint_269a.bin` | Robin_24G Car 主板 | `0x4000` | 17716 | `F8E59BD29D35C2D8138F9CE60D5202C32907DFB50C7B469EFF60DF123B5C5C38` |

六轴维护镜像使用 `-DC_MAINT_269A_EN=1`，默认输出 `0x269A` 二进制六轴帧，
约 100 Hz；校准脚本见 `manifest.json` 和 `tools/README.md`。

## 历史与归档

- 旧飞控版本和旧高度链路已从 `versions/` 活动目录移除，可按 Git 历史追溯。
- [archive/](archive/) 保存清理前 K3 5 Hz/130 点构建和已退役 BLS 诊断件，
  不进入当前入口。
- [history/INDEX.md](history/INDEX.md)：旧 K3 纯 P、旧 AutoAlt、退役 4 Hz
  原始气压诊断和 `README_DETAIL.md` 的现存路径与 Git 恢复方法。
- [archive/](archive/) 还保留更早的飞行、400 Hz、姿态、地面气压诊断镜像；
  逐项字节数和 SHA256 见 `manifest.json` 的 `archive` 数组。
- `../firmware_baseline/`：出厂原始镜像，保持原路径。

## 校验

```powershell
python firmware_delivery\verify_hashes.py
python firmware_delivery\test_verify_hashes.py
```

校验覆盖当前 baseline 的 BIN/ELF/map、辅助固件、历史镜像、归档镜像、
原始基线和本机 IDE 烧录目录副本。历史恢复件如不在当前树，先按
`history/INDEX.md` 或 `manifest.json` 的 `source_note` 恢复，再核对。
