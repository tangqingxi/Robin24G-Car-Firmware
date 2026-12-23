# 固件交付入口

## 当前唯一机载飞控基线

| 用途 | 版本 | BIN | 说明 |
|---|---|---|---|
| 机载飞控 | 手动总推力 + K3 无跳变 + 四元数姿态外环/偏航前馈，目标力矩直接解算四路 PWM，FTB 台架遥测，TC32 定点门禁，标准垂向链路，机载姿态遥测，桨风线性压力补偿，200 Hz 控制，5 Hz 高度、130 点最小二乘垂速 | [Robin_24G_Car_Flash.bin](versions/flight_baseline/Robin_24G_Car_Flash.bin) | [FLIGHT_BASELINE.md](versions/flight_baseline/FLIGHT_BASELINE.md)、[THRUST_BENCH.md](versions/flight_baseline/THRUST_BENCH.md) |

```text
BIN   38,612 字节  SHA256 04E30ED046DF43EDEA075D563F01EFCAB9E152B253227316E43A3DE18004CAF6
ELF  137,121 字节  SHA256 B82F404E228C0E0DC452B75D727661D3E5ED987128E542FDD5684499FFE894A7
map  155,456 字节  SHA256 E37AFB8350E1FBAB97344566BDB09EE5C3DFEB0F64D72E5A3139F6C5BFCAFC51
烧录地址 0x4000
```

同一目录的 BIN、ELF、map 来自同一次 IoT Studio `Robin_24G_Car_Flash`
Clean + Build。

桨风线性压力补偿和机载姿态遥测属于基线固定行为，不需要额外开关。
补偿量为 `ΔP = 0.062 × 四路实际 PWM 均值`（Pa），在取零和 HB 换算之前
扣除，补偿后的 HB 进入高度与垂速估计；ATT 以 10 Hz 回传姿态四元数。
控制链为：手动/K3 → 总推力 T；姿态 → q_des/q_err 四元数外环 + 偏航前馈
→ 角速度 P → 目标角加速度 → 目标力矩 → 总推力与力矩直接解算、逐路夹紧
→ 各路开方 PWM。旧 RateControl/差动混控、轴优先级和退让权重已移除。
拆桨台架使用 100 ms 周期的 FTB/FTA 文本帧：FTB 记录控制量和 K3 事件，
FTA 按实际 PWM 反算总推力/力矩与分配差额；步骤与判据见 `THRUST_BENCH.md`。

## 调参与烧录

| 内容 | 路径 |
|---|---|
| 垂向估计/控制参数 | `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/FlightTuning.h` 的“垂向估计与控制（唯一飞控链路）”区块 |
| 构建开关和公共时间常量 | `.../flight/FlightConfig.h` |
| 周期调度和完整链路 | `.../flight/FlightLoop.c` |
| 气压零点/HB | `.../flight/measurement/BaroHb.c` |
| 桨风线性补偿 | `.../flight/measurement/BaroPwmLinearComp.c`；0.062 Pa/PWM，基线固定启用 |
| 姿态控制/分配 | `.../flight/control/RateTorque.c` → `.../flight/control/MotorMixer.c`；Kp=30/18/19 s⁻¹，三轴直接解算、四路独立夹紧 |
| 机型参数 | `.../flight/model.h`；质量、悬停 PWM、惯量、力臂、推力系数、反扭矩比 |
| 姿态遥测 | `.../flight/measurement/AttitudeTelemetry.c`；10 Hz Q15 四元数 |
| 垂向估计 | `.../flight/estimation/BaroVerticalEstimate.c` |
| 垂向控制 | `.../flight/control/VerticalControl.c` |
| B6 遥测 | `.../flight/measurement/BaroTelemetry.c` |
| 截止频率换算 | `tools/gen_vertical_alpha.py` → `.../flight/estimation/BaroVerticalAlpha.h` |
| IDE 构建目标 | IoT Studio `Robin_24G_Car_Flash`；Clean + Build 后直接烧录 `Robin_24G_Car_Flash/Robin_24G_Car_Flash.bin` 到 `0x4000` |
| 独立 TC32 构建 | `python tools\build_tc32_flight.py`；无参数即当前基线，默认飞控/气压开启、64 Hz/OSR8、温度 1 Hz/OSR1 |
| COM14 采集 | `python tools\uart_sensor_monitor.py --baro-comp --port COM14`；B6 提供温补原始压力/补偿后 HB，K6 提供闭环高度/垂速，ATT 提供姿态 |

截止频率按 Hz 填写。`FlightTuning.h` 变化后，IDE 构建会先重跑
`gen_vertical_alpha.py`，再重编飞控对象；普通 Build 即可更新固件。

## 台架诊断固件（八个独立 BIN）

| 用途 | 镜像 | 说明 |
|---|---|---|
| 偏航零偏测量 | [Robin_24G_Car_yaw_bias_bench.bin](versions/yaw_bias_bench/Robin_24G_Car_yaw_bias_bench.bin) | [YAW_BIAS_BENCH.md](versions/yaw_bias_bench/YAW_BIAS_BENCH.md) |
| D9 电机分配、PWM 反解及 IMU 分段计时 | [Robin_24G_Car_loop_timing_D9_fast2.bin](versions/allocator_perf_bench/Robin_24G_Car_loop_timing_D9_fast2.bin) | [对比方法](versions/allocator_perf_bench/FLIGHT_LOOP_TIMING.md) |
| D8 Fast 姿态及角速度定点运算对比 | [Robin_24G_Car_loop_timing_D8_fast.bin](versions/allocator_perf_bench/Robin_24G_Car_loop_timing_D8_fast.bin) | [对比方法](versions/allocator_perf_bench/FLIGHT_LOOP_TIMING.md) |
| D8 飞控时序与气压预算诊断 | [Robin_24G_Car_loop_timing_D8.bin](versions/allocator_perf_bench/Robin_24G_Car_loop_timing_D8.bin) | [采集与字段说明](versions/allocator_perf_bench/FLIGHT_LOOP_TIMING.md) |
| D7 气压采样状态诊断 | [Robin_24G_Car_D7_3B96B20F.bin](versions/allocator_perf_bench/Robin_24G_Car_D7_3B96B20F.bin) | [采集与字段说明](versions/allocator_perf_bench/FLIGHT_LOOP_TIMING.md) |
| 饱和性能测量 | [Robin_24G_Car_allocator_perf_bench.bin](versions/allocator_perf_bench/Robin_24G_Car_allocator_perf_bench.bin) | [ALLOCATOR_PERF_BENCH.md](versions/allocator_perf_bench/ALLOCATOR_PERF_BENCH.md) |
| 姿态估计 Kp 对比（停桨） | [Robin_24G_Car_att_kp_bench.bin](versions/att_kp_bench/Robin_24G_Car_att_kp_bench.bin) | [ATT_KP_BENCH.md](versions/att_kp_bench/ATT_KP_BENCH.md) |
| 姿态估计 Kp 对比（带桨 2.0/6.0/10.0） | [Robin_24G_Car_att_kp_bench_motor_on.bin](versions/att_kp_bench_motor_on/Robin_24G_Car_att_kp_bench_motor_on.bin) | [ATT_KP_BENCH_MOTOR_ON.md](versions/att_kp_bench_motor_on/ATT_KP_BENCH_MOTOR_ON.md) |

```text
偏航零偏 BIN 36,612 字节 SHA256 AA2A474CCD9B5E503724B96491FE03EDAF400BDC96C4430D86E71A0470E474FA
饱和性能 BIN 39,044 字节 SHA256 0592B67DFC2C8CE422C95ECD8E378F988903B4AC75201F2B0366FA349FDBDF57
姿态 Kp 停桨 BIN 36,772 字节 SHA256 A28431872CDE91C24D639E0A72AEE9ACDAE6E85548770B4DC99F586C07AB1DD0
姿态 Kp 带桨 BIN 35,412 字节 SHA256 6D8A8C9E911B52DFC39A68BC7A3A1023B35E01490E74914ADB01B46904726435
烧录地址 0x4000
```

偏航零偏：`-DC_YAW_BIAS_BENCH=1`，采集 `python tools\uart_sensor_monitor.py --yaw-bias --port COM14`。
饱和性能：`-DC_ALLOC_PERF_BENCH=1`，采集 `python tools\uart_sensor_monitor.py --allocator-perf --port COM14`。
三个诊断宏不能同时打开；正式基线默认都为 0。默认打开实时窗口并写 CSV，关闭窗口保存并释放串口。
姿态 Kp 对比采集：`python tools\uart_sensor_monitor.py --att-kp --port COM14`。

## 辅助固件

| 用途 | 文件 | 适用设备 | 烧录地址 |
|---|---|---|---|
| 无 OTA bootloader | [Robin_24G_Bootloader_no_ota.bin](auxiliary/Robin_24G_Bootloader_no_ota.bin) | Robin_24G Car 主板 | `0x0` |
| 遥控器恢复 | [Robin_24G_Remote_logkey.bin](auxiliary/Robin_24G_Remote_logkey.bin) | Robin_24G 遥控器 | `0x0` |
| 六轴校准维护 | [Robin_24G_Car_maint_269a.bin](auxiliary/Robin_24G_Car_maint_269a.bin) | Robin_24G Car 主板 | `0x4000` |

辅助固件的字节数、SHA256 和串口协议见
[INVENTORY.md](INVENTORY.md) 和 [manifest.json](manifest.json)。

## 历史与归档

- 旧飞控版本（旧 K3、hover166、cascade、BHL/BLS、旧高度链路）已从
  `versions/` 活动目录移除，可按 Git 历史追溯。
- 清理前 K3 5 Hz/130 点构建和已退役 BLS 诊断件保存在
  [archive/](archive/) 下，不进入当前入口。
- [history/INDEX.md](history/INDEX.md) 记录旧 K3 纯 P、旧 AutoAlt 和退役
  气压诊断的路径与 Git 恢复方法。
- `firmware_baseline/` 保持出厂原始镜像，不随日常构建覆盖。

## 校验

```powershell
python firmware_delivery\verify_hashes.py
python firmware_delivery\test_verify_hashes.py
```

`verify_hashes.py` 按 [manifest.json](manifest.json) 核对当前 baseline 的
BIN/ELF/map、辅助固件、历史和归档镜像；`test_verify_hashes.py` 是校验
脚本的退出码自测。
