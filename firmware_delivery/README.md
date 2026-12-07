# 固件交付入口

## 当前唯一机载飞控基线

| 用途 | 版本 | BIN | 说明 |
|---|---|---|---|
| 机载飞控 | 标准垂向链路，200 Hz 控制，5 Hz 高度、130 点最小二乘垂速 | [Robin_24G_Car_Flash.bin](versions/flight_baseline/Robin_24G_Car_Flash.bin) | [FLIGHT_BASELINE.md](versions/flight_baseline/FLIGHT_BASELINE.md) |

```text
BIN   34,036 字节  SHA256 E54145F211ECAC593E19B8183908014D4C29FC4D7E5A5B7FFD1ABFE246CEB048
ELF  163,034 字节  SHA256 2CB2E66432C87DAF764C8DDF7E944D1FA9C86E512995DAE79C5591C63A10AE66
map  148,043 字节  SHA256 1A549D61AD5BE9FA7AA6603F3A00E88463B6180238EEF309D45955AA571236D9
烧录地址 0x4000
```

同一目录的 BIN、ELF、map 来自同一次 IoT Studio `Robin_24G_Car_Flash`
Clean + Build。

## 调参与烧录

| 内容 | 路径 |
|---|---|
| 垂向估计/控制参数 | `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/FlightTuning.h` 的“垂向估计与控制（唯一飞控链路）”区块 |
| 构建开关和公共时间常量 | `.../flight/FlightConfig.h` |
| 周期调度和完整链路 | `.../flight/FlightLoop.c` |
| 气压零点/HB | `.../flight/measurement/BaroHb.c` |
| 垂向估计 | `.../flight/estimation/BaroVerticalEstimate.c` |
| 垂向控制 | `.../flight/control/VerticalControl.c` |
| B6 遥测 | `.../flight/measurement/BaroTelemetry.c` |
| 截止频率换算 | `tools/gen_vertical_alpha.py` → `.../flight/estimation/BaroVerticalAlpha.h` |
| IDE 构建目标 | IoT Studio `Robin_24G_Car_Flash`；Clean + Build 后直接烧录 `Robin_24G_Car_Flash/Robin_24G_Car_Flash.bin` 到 `0x4000` |
| 独立 TC32 构建 | `python tools\build_tc32_flight.py`；无参数即当前基线，默认飞控/气压开启、64 Hz/OSR8、温度 1 Hz/OSR1 |
| COM14 采集 | `python tools\uart_sensor_monitor.py --baro-comp --port COM14`；B6 提供温补压力/HB，K6 提供闭环高度/垂速 |

截止频率按 Hz 填写。`FlightTuning.h` 变化后，IDE 构建会先重跑
`gen_vertical_alpha.py`，再重编飞控对象；普通 Build 即可更新固件。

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

## 测量固件（仅 feat/baro-pwm-measurement）

| 用途 | 镜像 | 说明 |
|---|---|---|
| 桨风压力测量 | [Robin_24G_Car_Flash.bin](versions/baro_pwm_measurement/Robin_24G_Car_Flash.bin) | [BARO_PWM_MEASUREMENT.md](versions/baro_pwm_measurement/BARO_PWM_MEASUREMENT.md) |

测量固件用 `-DC_BARO_PWM_MEASURE=1` 构建，每个有效压力样本追加 PM 帧；
main 上的 `flight_baseline` 仍为测量关闭的正式基线。

## 试飞固件（本分支）

| 用途 | 镜像 | 说明 |
|---|---|---|
| 桨风线性压力补偿试飞 | [Robin_24G_Car_Flash.bin](versions/baro_pwm_linear_flight_test/Robin_24G_Car_Flash.bin) | [BARO_PWM_LINEAR_FLIGHT_TEST.md](versions/baro_pwm_linear_flight_test/BARO_PWM_LINEAR_FLIGHT_TEST.md) |

试飞固件同时开启 `C_BARO_PWM_LINEAR_COMP` 和 `C_BARO_PWM_MEASURE`；
原测量 BIN 及其交付目录保留。

## 校验

```powershell
python firmware_delivery\verify_hashes.py
python firmware_delivery\test_verify_hashes.py
```

`verify_hashes.py` 按 [manifest.json](manifest.json) 核对当前 baseline 的
BIN/ELF/map、辅助固件、历史和归档镜像；`test_verify_hashes.py` 是校验
脚本的退出码自测。
