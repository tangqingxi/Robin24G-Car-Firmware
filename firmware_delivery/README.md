# 固件交付入口

## 先看这几项

| 用途 | 版本 | BIN | 说明 |
|---|---|---|---|
| 日常飞行 | 现行 baseline（源码 29215e9） | [Robin_24G_Car_flight_control_baseline.bin](Robin_24G_Car_flight_control_baseline.bin) | [INVENTORY.md](INVENTORY.md) |
| 当前 K3 | 200 Hz K3 中位定高/杆量控垂速（10 Hz 高度 / 3 Hz 垂速） | [Robin_24G_Car_baro64_k3_200.bin](versions/baro64_k3_200/Robin_24G_Car_baro64_k3_200.bin) | [BARO64_K3_200.md](versions/baro64_k3_200/BARO64_K3_200.md) |
| 历史 K3 | 64 Hz 悬停 166 中位定高（已归档） | [Robin_24G_Car_baro64_k3_cascade_hover166.bin](versions/hover166/Robin_24G_Car_baro64_k3_cascade_hover166.bin) | [BARO64_K3_CASCADE_HOVER166.md](versions/hover166/BARO64_K3_CASCADE_HOVER166.md) |
| 历史回退 | K3 锁存油门 P–PI（已归档） | [Robin_24G_Car_baro64_k3_cascade_pi.bin](versions/cascade_pi/Robin_24G_Car_baro64_k3_cascade_pi.bin) | [BARO64_K3_CASCADE_PI.md](versions/cascade_pi/BARO64_K3_CASCADE_PI.md) |
| 诊断 | 64 Hz 纯气压高度/垂速验证 | [Robin_24G_Car_baro64_est_diag.bin](versions/baro64_est_diag/Robin_24G_Car_baro64_est_diag.bin) | [BARO64_EST_DIAG.md](versions/baro64_est_diag/BARO64_EST_DIAG.md) |
| 电机诊断 | 64 Hz 气压计电机诊断（PM/MK） | [Robin_24G_Car_baro64_motor_diag.bin](versions/baro64_motor_diag/Robin_24G_Car_baro64_motor_diag.bin) | [BARO64_MOTOR_DIAG.md](versions/baro64_motor_diag/BARO64_MOTOR_DIAG.md) |
| 低通诊断 | 64 Hz 气压低通 BHL（5/10/20 Hz，cm） | [Robin_24G_Car_baro64_bhl_diag.bin](versions/baro64_bhl_diag/Robin_24G_Car_baro64_bhl_diag.bin) | [BARO64_BHL_DIAG.md](versions/baro64_bhl_diag/BARO64_BHL_DIAG.md) |
| 高度/垂速诊断 | 200 Hz BHL 高度低通 + 单路垂速（5/10/20 Hz，cm/cm/s） | [Robin_24G_Car_baro64_bhl200_diag.bin](versions/baro64_bhl200_diag/Robin_24G_Car_baro64_bhl200_diag.bin) | [BARO64_BHL200_DIAG.md](versions/baro64_bhl200_diag/BARO64_BHL200_DIAG.md) |

关键 BIN 的关键信息：

```text
baseline      24516 字节  SHA256 C4DE867D9C8C0B0937382EABF50DAFD307FD43BDA2994A98DE43473FEAAB07F2  0x4000
hover166      33572 字节  SHA256 F1B0EB6E8E4628E9803B3A9D548AFE64DAF2E07C3F2D8CFFFF9EA0D64C269358  0x4000
cascade_pi    33220 字节  SHA256 7AB64926B362B6398C565C82B9033D8B1B97445DD236E9FED3A8B9030E7403D2  0x4000
baro64_diag   33300 字节  SHA256 3B66D2947F1F7B4E5570AFEAAD6A847DB8D79EA0433976054335EB63FAD67207  0x4000
motor_diag    34388 字节  SHA256 570FC0E71843F383BB34887E6DFA751F302FC0BE034167F9C6579DE03A519252  0x4000
bhl_diag      31860 字节  SHA256 21ACD680AFDC9BBCEE010367D7E8DFA4D3CD1B730483747CD14302B2FEDD5F2E  0x4000
bhl_ide       31860 字节  SHA256 A0AE4228A961BF554EDE2030FBCB5D87C626B1FB9DD312A2454975222B799F4B  0x4000
bhl200_diag   32452 字节  SHA256 1708EF58FC9DB7AC9B44F1D9D45B7785E20F7834BCE1B6B2143ED40CCAFB1F8E  0x4000
k3_200        34628 字节  SHA256 F393CF7C507B61FBB4947183E45F38A697478C9FE2249308D05CE6DA19518CA9  0x4000
```

版本包内均含同次构建的 BIN、ELF、map 和说明。校验命令见文末。

## 常用源码位置

| 内容 | 路径 |
|---|---|
| 飞控调参（K3 定高/杆量控垂速、滤波时间常数） | `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/FlightTuning.h` |
| 构建开关和互斥检查 | `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/FlightConfig.h` |
| 正常飞控入口（200 Hz、RcInput、混控、FlightSafety） | `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/FlightLoop.c` |
| K3 定高/杆量控垂速（纯 P/P–PI 回退） | `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/control/K3Hold.c` |
| 64 Hz 纯气压估计和 B6 | `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/flight/diagnostics/Baro64Est.c` |
| BHL 低通系数 | `FlightTuning.h` 的“64 Hz BHL”区（`C_BARO64_BHL_ALPHA5/10/20_Q16`）和“200 Hz 高度低通诊断”区（`C_BARO64_BHL200_ALPHA5/10/20_Q16`、`C_BARO64_BHL200_VZ_FC_HZ`、`C_BARO64_BHL200_VZ_HEIGHT_CH`） |
| BHL 低通诊断模块 | `.../flight/diagnostics/BaroBhlDiag.c`；64 Hz 逐样本滤波 / 200 Hz 逐控制拍高度+单路垂速 |
| K3 200 Hz 估计器 | `flight/estimation/Baro200Est.c/.h`；FlightTuning 的 `C_BARO64_K3_200_HEIGHT_FC_HZ`/`C_BARO64_K3_200_VZ_FC_HZ` |
| K3 200 Hz 系数生成 | `tools/gen_baro200_alpha.py` → `flight/estimation/Baro200Alpha.h`；IDE `makefile.targets` 在 FlightTuning 变化后自动重跑 |
| K3 控制律 | `flight/control/K3Hold.c/.h`；中位锁高/离中 1500/500/P–PI/NED/失效交回 |
| B6/电机诊断 64 Hz 估计 | `flight/diagnostics/Baro64Est.c`；`C_BARO64_B6_HEIGHT_FC_HZ`/`C_BARO64_B6_VZ_FC_HZ` |
| BHL 界面/CSV（64 Hz 五子图 / 200 Hz 六子图） | `python tools/baro_bhl_monitor.py --port COM14 --csv data/logs/baro_bhl.csv` |
| 200 Hz 高度/垂速离线回放 | `matlab -batch "addpath('tools'); plot_baro_bhl200('data/logs/baro_bhl_20261207_150547.csv')"` |
| IDE 默认 K3 构建 | `TC_PLATFORM_SDK_122X` / `Robin_24G_Car_Flash` 已切 `C_BARO64_K3_200=1`；Clean+Build 生成 `Robin_24G_Car_Flash/Robin_24G_Car_Flash.bin`；`makefile.targets` 在 FlightTuning.h 变化后生成 Q16 并补 `Baro200Est.o` |
| COM14 实时界面入口 | `tools/uart_sensor_monitor.py --baro-comp --port COM14` |
| TC32 构建脚本 | `tools/build_tc32_flight.py` |
| 完整关键回归入口 | `tools/regression/run_key_regression.ps1` |

## 辅助固件

| 用途 | 文件 | 适用设备 | 烧录地址 |
|---|---|---|---|
| 无 OTA bootloader | [Robin_24G_Bootloader_no_ota.bin](auxiliary/Robin_24G_Bootloader_no_ota.bin) | Robin_24G Car 主板 | `0x0` |
| 遥控器恢复 | [Robin_24G_Remote_logkey.bin](auxiliary/Robin_24G_Remote_logkey.bin) | Robin_24G 遥控器 | `0x0` |
| 六轴校准维护 | [Robin_24G_Car_maint_269a.bin](auxiliary/Robin_24G_Car_maint_269a.bin) | Robin_24G Car 主板 | `0x4000` |

辅助固件详细字段（字节数、SHA256、串口协议）见
[INVENTORY.md](INVENTORY.md) 和 [manifest.json](manifest.json)。

## 版本包

```text
versions/baro64_k3_200/  当前 K3 200 Hz（10 Hz 高度/3 Hz 垂速）：BIN/ELF/map/BARO64_K3_200.md
versions/hover166/       历史 64 Hz K3 悬停 166：BIN/ELF/map/BARO64_K3_CASCADE_HOVER166.md
versions/cascade_pi/     历史 K3 锁存油门 P–PI：BIN/ELF/map/BARO64_K3_CASCADE_PI.md
versions/baro64_est_diag/ 64 Hz 纯气压诊断：BIN/ELF/map/BARO64_EST_DIAG.md
versions/baro64_motor_diag/ 64 Hz 气压计电机诊断：BIN/ELF/map/BARO64_MOTOR_DIAG.md
versions/baro64_bhl_diag/ 64 Hz 气压低通 BHL：独立诊断包；IDE 默认已切 K3 200Hz；BIN/ELF/map/BARO64_BHL_DIAG.md
versions/baro64_bhl200_diag/ 200 Hz BHL 高度+单路垂速：BIN/ELF/map/回放图/BARO64_BHL200_DIAG.md
```

## 实验记录

- [实验索引](../docs/EXPERIMENTS.md)：64 Hz 抬放、十分钟静置、桌面振动、
  CUAV/PX4 对照的原始数据、图、哈希和结论。
- [电机诊断台架采集](versions/baro64_motor_diag/BARO64_MOTOR_DIAG_BENCH.md)：
  固定机身、停桨/分档/恢复、可选无桨对照和按实际 PWM 分析。

## 历史与归档

- [history/INDEX.md](history/INDEX.md)：旧纯 P、旧 AutoAlt、退役气压诊断
  的现存路径和 Git 恢复方法。
- [archive/](archive/)：更早的历史镜像和
  `archive/height_diag_20261205/` 归档。
- `firmware_baseline/`：出厂原始镜像，保持原路径，不随日常构建覆盖。

## 校验

```powershell
python firmware_delivery\verify_hashes.py
python firmware_delivery\test_verify_hashes.py
```

`verify_hashes.py` 按 [manifest.json](manifest.json) 校验 BIN 以及配套
ELF/map；`test_verify_hashes.py` 是校验脚本的退出码自测。
