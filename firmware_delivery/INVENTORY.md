# 固件清单

本清单是人工阅读版；机器可读的路径、字节数和 SHA256 以
[manifest.json](manifest.json) 为准。入口见 [README.md](README.md)。

## 当前唯一机载飞控基线

| 项目 | 值 |
|---|---|
| 文件 | `versions/flight_baseline/Robin_24G_Car_Flash.bin` |
| 同次构建 | `Robin_24G_Car_Flash.elf`、`Robin_24G_Car_Flash.map` |
| 说明 | [FLIGHT_BASELINE.md](versions/flight_baseline/FLIGHT_BASELINE.md)、[THRUST_BENCH.md](versions/flight_baseline/THRUST_BENCH.md) |
| 构建开关 | `-DC_FLIGHT_CONTROL_EN=1 -DC_FLIGHT_BARO_EN=1 -DC_BARO_SAMPLE_HZ=64 -DC_BARO_OSR=8 -DC_BARO_TEMP_SAMPLE_HZ=1 -DC_BARO_TEMP_OSR=1`；线性补偿、姿态遥测和力矩驱动分配为基线固定行为，无额外开关 |
| 字节数 | BIN 38,612 / ELF 137,121 / map 155,456 |
| SHA256 | BIN `04E30ED046DF43EDEA075D563F01EFCAB9E152B253227316E43A3DE18004CAF6`；ELF `B82F404E228C0E0DC452B75D727661D3E5ED987128E542FDD5684499FFE894A7`；map `E37AFB8350E1FBAB97344566BDB09EE5C3DFEB0F64D72E5A3139F6C5BFCAFC51` |
| 烧录地址 | `0x4000` |
| 反馈链 | 总推力：手动/K3 → T → 四路共同 T/4 + 三轴力矩 → 独立夹紧 → 开方 PWM → FlightSafety。姿态：姿态估计 → q_des/q_err 四元数外环 + 偏航前馈 → 角速度 P → α → τ。垂向：64 Hz 温补压力 → FlightSafety 实际 PWM → 线性补偿 → BaroHb 零点/HB → BaroVerticalEstimate → VerticalControl |
| 控制参数 | 姿态外环 roll/pitch=1500/256≈5.859 s⁻¹，yaw=512/256=2.0 s⁻¹（台架初值）；roll/pitch 目标角速度不硬限幅；yaw 摇杆增益 3072（默认满杆 3 rad/s，可调高）；角速度 P=30/18/19 s⁻¹；手动 T=0/mg/四路上限；中位死区 30；位置 P=0.15 s⁻¹；离中满杆上升 0.50 m/s、下降 0.25 m/s；共用垂速 P=3、I=0.10 s⁻²；积分约 4g 状态、a_cmd 2g；修正 1/拍、交回 4/拍、输出 ±1000 |
| 调参入口 | `flight/FlightTuning.h` 的姿态/角速度环与“垂向估计与控制”区块；机型物理参数在 `flight/model.h`；截止频率按 Hz 填写，构建自动生成 Q16 |
| 遥测 | FTB/FTA 100 ms 周期且从同一控制拍锁存。FTB 输出模式、杆量、请求总推力、姿态/偏航目标、目标/实测角速度、目标力矩、四路实际 PWM、饱和、耗时/跳拍/漏发，以及 K3 事件前一拍/首拍总推力；FTA 输出 armed、按实际 PWM 反算的 T/τ、差额、碰限位图和每路推力估算；B6/K6/ATT 保持原协议 |
| 主机回归 | 通过：总推力 0/mg/上限、零推力带姿态误差四路 0、K3 同包改杆首拍继承上一拍 T、解锁首拍/锁存 K3 不接管、上锁中位后低杆解锁同包与分包同拍四路 0、K3 激活后姿态单拍失败再解锁仍关闭、−250 与最低杆+同拍中杆解锁首拍四路 0、K3 低推力及 −306/−300 零误差不漂移、按键/气压/上锁事件、K3 修正与积分限位推力映射、偏航打杆固定估计航向/正负前馈、回中锁 56°/扰动回 56°/再打杆解除、零推力待锁与恢复/重新解锁、q_yaw/q_des 与日志同源、纯 roll/pitch 正反和独立外环 Kp、偏航前馈水平/倾斜投影、q±/±180、力矩/PWM 190/199/181、FTB 122 字节 + FTA 85 字节、UART 忙跨拍和上锁不记碰限、ELF 门禁 |
| 直接推力分配回归 | 通过：零力矩四路等于基础 PWM；三轴正负号；未碰限四路等于直接解算；负推力先夹下限；单/多路独立截断；低高油门和基础 PWM 0/500；旧边界 235 PWM；量化误差 ≤57 Q16；基础推力和开方使用 32 位运算 |
| TC32 定点乘法 | 通过：`RateTorque_Update`、`MotorMixer_Allocate` 源对象无 `__muldi3`；最终 IoT Studio 正式 ELF 不再包含 `__muldi3` |
| 端到端力矩/PWM | 通过：基础 190、零误差四路 190；俯仰 +1 rad/s → τ=+1134 Q20、前/后 199/181；-1 rad/s → 181/199；日志 `RATE_MIXER_E2E.log` |
| 目标角速度回归 | 通过：roll/pitch 6000 Q10（>4 rad/s）不被夹紧；yaw 增益 4096 时满杆 4096 Q10（>3 rad/s）原样通过，中位 0；±30° 倾角仍夹紧 |
| 惯量影响回归 | 通过：覆盖 roll 惯量为 74 Q20 后，同一角速度误差下真实 FlightLoop 的 left-right PWM 差动由 17 增至 34 |
| 线性补偿回归 | 通过：0/60/190/330 PWM 为 0/37/118/205 计数，四路 60/190/330/0 为 90 计数；HB 修正方向、重复样本不重复扣补偿、原始压力保留，补偿后 HB 进入高度/垂速估计链 |
| 姿态遥测回归 | 通过：就绪前不发 ATT，UART 忙时不丢帧，解锁后 100 ms 节奏，tick 回绕正确 |
| IDE 构建 | 通过：IoT Studio `Robin_24G_Car_Flash` Clean + Build，0 error；6 个 warning 均来自既有驱动；门禁放在生成 BIN 之前，旧 ELF 验证 make 失败且无 BIN；改参普通 Build 已验证能更新固件 |
| TC32 独立构建 | 通过：无参数 `python tools\build_tc32_flight.py` 构建并执行 ELF 门禁；BIN 38,612 字节，应用区余 6,444；bss 末 `0x841D9A`，600 字节栈后余 14；SHA256 `D7F48B551185578916AA1E51E1CD3CB118B913EDD3C57B4A292F494189C2257D`；与 IDE BIN 因链接路径/对象顺序不同而字节不同 |
| 应用区 | text 38,124；data 408；bss 2,334；BIN 末 `0xD6D4`；`0x4000` 起应用区剩余 6,444 字节 |
| RAM | IDE `_end_bss_ = 0x841D8E`；链接脚本按 600 字节栈预留，上限 `0x841DA8`，余 26 字节；独立 TC32 末 `0x841D9A`，余 14 |
| 定点与栈 | 力矩、总推力和开方不使用 64 位乘法；四元数乘法/三角函数有界 32 位；K3 推力反解只用 32 位乘除；600 字节栈预留，bss 后空档 26（独立 14）；ELF 门禁扫描 64 位乘除运行库 |
| 调度预算 | 200 Hz 周期 5 ms；分配器为一次四路直接解算和三轴乘除，无两段区间搜索；TC32 实际耗时待板测 |
| 板测 | 待用户烧录 `0x4000` 后地面静止、抬放、回中和试飞验证 |


## 台架诊断固件

### 控制周期和气压采样

| 用途 | 镜像 | 说明 |
|---|---|---|
| D9 电机分配、PWM 反解及 IMU 分段计时 | [Robin_24G_Car_loop_timing_D9_fast2.bin](versions/allocator_perf_bench/Robin_24G_Car_loop_timing_D9_fast2.bin) | [对比方法](versions/allocator_perf_bench/FLIGHT_LOOP_TIMING.md) |
| D8 Fast 姿态及角速度定点运算对比 | [Robin_24G_Car_loop_timing_D8_fast.bin](versions/allocator_perf_bench/Robin_24G_Car_loop_timing_D8_fast.bin) | [对比方法](versions/allocator_perf_bench/FLIGHT_LOOP_TIMING.md) |
| D8 飞控时序与气压预算诊断 | [Robin_24G_Car_loop_timing_D8.bin](versions/allocator_perf_bench/Robin_24G_Car_loop_timing_D8.bin) | [采集与字段说明](versions/allocator_perf_bench/FLIGHT_LOOP_TIMING.md) |
| D7 气压采样状态诊断 | [Robin_24G_Car_D7_3B96B20F.bin](versions/allocator_perf_bench/Robin_24G_Car_D7_3B96B20F.bin) | [采集与字段说明](versions/allocator_perf_bench/FLIGHT_LOOP_TIMING.md) |

旧版滚转积分试验镜像已移至 [archive](archive/Robin_24G_Car_RollI3_Reset_F6238CF4.bin)。

### 偏航零偏测量

| 项目 | 值 |
|---|---|
| 文件 | `versions/yaw_bias_bench/Robin_24G_Car_yaw_bias_bench.bin` |
| 同次构建 | `versions/yaw_bias_bench/Robin_24G_Car_yaw_bias_bench.elf`、`.map` |
| 说明 | [YAW_BIAS_BENCH.md](versions/yaw_bias_bench/YAW_BIAS_BENCH.md) |
| 构建开关 | `-DC_YAW_BIAS_BENCH=1`；正式基线默认 0 |
| 字节数 | BIN 36,612 / ELF 168,207 / map 223,138 |
| SHA256 | BIN `AA2A474CCD9B5E503724B96491FE03EDAF400BDC96C4430D86E71A0470E474FA`；ELF `B9CC1748F0B75B237760FC34BB1D19681C56904E5B1763C7421CA6985265F610`；map `07D1B5DF16A35D2816C7C3DF17A0D18348966CB76CBA4BEAAB850C4B7343C7BB` |
| 烧录地址 | `0x4000` |
| 构建 | TC32 独立构建；text 36,112；data 408；bss 2,290；应用区余 8,444；bss 末 `0x841D62`；600 字节栈预留后空档 70；UART 缓冲 152 |
| 采集 | `python tools\uart_sensor_monitor.py --yaw-bias --port COM14`；默认窗口 + CSV |
| 验证 | 等待解锁、自动档位、缺档/中断、UART 忙、急停/失联清零和新旧 YBS 解析通过；板测待测 |

### 饱和性能测量

| 项目 | 值 |
|---|---|
| 文件 | `versions/allocator_perf_bench/Robin_24G_Car_allocator_perf_bench.bin` |
| 同次构建 | `versions/allocator_perf_bench/Robin_24G_Car_allocator_perf_bench.elf`、`.map` |
| 说明 | [ALLOCATOR_PERF_BENCH.md](versions/allocator_perf_bench/ALLOCATOR_PERF_BENCH.md) |
| 构建开关 | `-DC_ALLOC_PERF_BENCH=1`；正式基线默认 0 |
| 字节数 | BIN 39,044 / ELF 138,941 / map 229,008 |
| SHA256 | BIN `0592B67DFC2C8CE422C95ECD8E378F988903B4AC75201F2B0366FA349FDBDF57`；ELF `157E1E8285C92032DA56E5CD14330822ADABF6E6F82594C326C7CAF875AA9D22`；map `787E638743D9B4537B716F824FDC4D8DFB8EE4A97A1174AFEF085050FD7682C8` |
| 烧录地址 | `0x4000` |
| 构建 | TC32 独立构建；text 38,544；data 408；bss 2,346；应用区余 6,012；bss 末 `0x841D9A`；600 字节栈预留后空档 14；UART 缓冲 164 |
| 采集 | `python tools\uart_sensor_monitor.py --allocator-perf --port COM14`；默认窗口 + CSV |
| 验证 | 正式分配链、退让段 1/2、整拍计时、UART 忙保留最大值、重解锁隔离、急停/失联清零和新旧 YBA 解析通过；板测待测 |

### 姿态估计 Kp 对比

| 项目 | 值 |
|---|---|
| 文件 | `versions/att_kp_bench/Robin_24G_Car_att_kp_bench.bin` |
| 同次构建 | `versions/att_kp_bench/Robin_24G_Car_att_kp_bench.elf`、`.map` |
| 说明 | [ATT_KP_BENCH.md](versions/att_kp_bench/ATT_KP_BENCH.md) |
| 构建开关 | `-DC_ATT_KP_BENCH=1 -DC_FLIGHT_CONTROL_EN=1`；正式基线默认 0 |
| 字节数 | BIN 36,772 / ELF 167,577 / map 214,102 |
| SHA256 | BIN `A28431872CDE91C24D639E0A72AEE9ACDAE6E85548770B4DC99F586C07AB1DD0`；ELF `B6E2754F2FD0D2964E3CF4DE2AB949D522C1EC8B69D2C1ACDD87998BE56EAA66`；map `5CA3BE7637A6C34AA1F0C43ACB3D21CD2847AD653A94EAA778A50E36E5B4154F` |
| 烧录地址 | `0x4000` |
| 构建 | TC32 独立构建；text 36,276；data 408；bss 2,334；应用区余 8,284；bss 末 `0x841D8E`；600 字节栈预留后空档 26；UART 缓冲 96（ATTK v2 帧 95） |
| 采集 | `python tools\uart_sensor_monitor.py --att-kp --port COM14`；默认窗口 + CSV |
| 验证 | Kp 0.5/1.0/2.0 定点、0.5 组与基线一致、120 ms 断采端点清除/四元数保留/恢复首拍、32 位 dt、两帧间长间隔计数、初始化/IMU 无效/UART 忙/跳拍和 v1/v2 解析通过；板测待测 |

### 姿态估计 Kp 对比（带桨 2.0/6.0/10.0，motor_on）

| 项目 | 值 |
|---|---|
| 文件 | `versions/att_kp_bench_motor_on/Robin_24G_Car_att_kp_bench_motor_on.bin` |
| 同次构建 | `versions/att_kp_bench_motor_on/Robin_24G_Car_att_kp_bench_motor_on.elf`、`.map` |
| 说明 | [ATT_KP_BENCH_MOTOR_ON.md](versions/att_kp_bench_motor_on/ATT_KP_BENCH_MOTOR_ON.md) |
| 构建开关 | `-DC_ATT_KP_BENCH=1 -DC_ATT_KP_MOTOR_ON=1 -DC_FLIGHT_CONTROL_EN=1`；正式基线默认 0 |
| 字节数 | BIN 35,412 / ELF 166,383 / map 224,016 |
| SHA256 | BIN `6D8A8C9E911B52DFC39A68BC7A3A1023B35E01490E74914ADB01B46904726435`；ELF `555D8FCC8B89EB42CB6A54EE39F1722C37C063F38768CCD0E860009C3B89CBAF`；map `8CBD590101317C3A713904088D6F602DD9E41A8B34A2C59C07D8206F486BF4C9` |
| 烧录地址 | `0x4000` |
| 构建 | TC32 独立构建；text 34,920；data 408；bss 2,350；应用区余 9,644；bss 末 `0x841D9A`；600 字节栈预留后空档 10；UART 缓冲 104（ATTK v3 帧 104） |
| 采集 | `python tools\uart_sensor_monitor.py --att-kp --port COM14`；默认窗口 + CSV |
| 验证 | 低杆解锁、高油门拒绝、油门四路等 PWM、姿态/K3 不影响输出、上锁/急停/失联清零、ATTK v3 PWM/解锁字段、Kp 2.0/6.0/10.0 正负误差和 `__muldi3` 路径检查通过；板测待测 |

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
