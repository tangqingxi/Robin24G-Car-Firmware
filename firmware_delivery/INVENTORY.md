# 固件清单

本清单是人工阅读版；机器可读的路径、字节数和 SHA256 以
[manifest.json](manifest.json) 为准。入口见 [README.md](README.md)。

## 日常飞行基线

| 项目 | 值 |
|---|---|
| 文件 | `Robin_24G_Car_flight_control_baseline.bin` |
| 源码 | `29215e9988de9ed1ca9b13e34805a31c864c54e1`（29215e9） |
| 构建开关 | `-DC_FLIGHT_CONTROL_EN=1`，气压关闭 |
| 字节数 | 24516 |
| SHA256 | `C4DE867D9C8C0B0937382EABF50DAFD307FD43BDA2994A98DE43473FEAAB07F2` |
| 烧录地址 | `0x4000` |
| 主机回归 / TC32 | 历史记录通过；本轮未重建 |
| 板测 | 归档 fb28cc3 镜像有实飞记录；本镜像未在本轮烧录 |

## 当前 K3：200 Hz 中位定高/杆量控垂速（10 Hz 高度 / 3 Hz 垂速）

```text
versions/baro64_k3_200/Robin_24G_Car_baro64_k3_200.bin
versions/baro64_k3_200/Robin_24G_Car_baro64_k3_200.elf
versions/baro64_k3_200/Robin_24G_Car_baro64_k3_200.map
versions/baro64_k3_200/BARO64_K3_200.md
```

| 项目 | 值 |
|---|---|
| 定位 | 当前 K3 代码基准和默认 IDE 构建；替代 64 Hz hover166 |
| 源码 | `a25173a`（K3 接 200 Hz 估计链 + 旧版本清理） |
| 构建开关 | `-DC_FLIGHT_CONTROL_EN=1 -DC_BARO64_K3_200=1 -DC_FLIGHT_BARO_EN=1 -DC_BARO_SAMPLE_HZ=64 -DC_BARO_OSR=8 -DC_BARO_TEMP_SAMPLE_HZ=1 -DC_BARO_TEMP_OSR=1 -DFLIGHT_TUNING_GROUP=1` |
| 字节数 | BIN 34628 / ELF 163584 / map 303560 |
| SHA256 | BIN `F393CF7C507B61FBB4947183E45F38A697478C9FE2249308D05CE6DA19518CA9`；ELF `0EE187315C60C7A5740629F84CA8B568EBC7E456CDA43D70ED6CF34A1D819AF6`；map `05F78104A668719AA8CD371E3C621AB1E7117223C115927F73F6832385007384` |
| 烧录地址 | `0x4000`（BIN 末 `0xC744`，应用区剩余 10428 字节） |
| 反馈链 | 64 Hz HB → 200 Hz 每拍 10 Hz 高度 → 相邻拍差分/实际 dt → 唯一 3 Hz 垂速 → K3Hold_Update 同拍读取 |
| Hz 入口 | `FlightTuning.h`：`C_BARO64_K3_200_HEIGHT_FC_HZ=10.0f`、`C_BARO64_K3_200_VZ_FC_HZ=3.0f`；构建期生成 Q16 17546/5890（`Baro200Alpha.h`），逐拍定点 |
| K3 参数 | 中位死区 30；中位 H_P=9830；离中满杆 1500/500 mm/s；共用 VZ P=4、I=0.10 s⁻²；积分 4g 状态、a_cmd 2g；修正 1/拍、交回 4/拍、输出 ±1000；目标垂速中位不再 100/50 限幅 |
| 独立诊断 | B6/电机诊断参数移至 `C_BARO64_B6_HEIGHT_FC_HZ`/`C_BARO64_B6_VZ_FC_HZ`；BHL64/BHL200 诊断包不变 |
| 主机回归 | 通过：`baro200_est`（Q16、相邻压力帧 5 ms、10/3 Hz 频响、跳拍、恢复/年龄）、`k3_200`、`baro64_k3_200_flow`、完整 `run_key_regression.ps1` |
| TC32 | 通过；text 34128、data 408、bss 2230；无软浮点符号 |
| IDE | `TC_PLATFORM_SDK_122X`/`Robin_24G_Car_Flash` 已切 `C_BARO64_K3_200=1`；Clean+Build BIN 34628 字节 SHA `90E1295AB92209DA59A8535DE7AA67CFC07C61D3D5A806C21FEE7509EC410D3C` |
| 板测 | 待用户烧录；地面静止、抬放/回中、K6/B6 高度垂速和闭环确认 |

## 历史：64 Hz 悬停 166 中位定高（hover166 版本包，已归档）

```text
versions/hover166/Robin_24G_Car_baro64_k3_cascade_hover166.bin
versions/hover166/Robin_24G_Car_baro64_k3_cascade_hover166.elf
versions/hover166/Robin_24G_Car_baro64_k3_cascade_hover166.map
versions/hover166/BARO64_K3_CASCADE_HOVER166.md
```

| 项目 | 值 |
|---|---|
| 源码 | `2e3f0ba`（新版 K3 中位去限幅 + Hz 滤波入口） |
| 构建开关 | `-DC_FLIGHT_CONTROL_EN=1 -DC_BARO64_K3_CASCADE_HOVER166=1 -DC_FLIGHT_BARO_EN=1 -DC_BARO_SAMPLE_HZ=64 -DC_BARO_OSR=8 -DFLIGHT_TUNING_GROUP=1` |
| 字节数 | BIN 33572 / ELF 161412 / map 303637 |
| SHA256 | BIN `F1B0EB6E8E4628E9803B3A9D548AFE64DAF2E07C3F2D8CFFFF9EA0D64C269358` |
| 烧录地址 | `0x4000`（结束 `0xC324`，应用区剩余 11484 字节） |
| 关键参数 | 高度截止 0.05305165 Hz（编译期→3000 ms；纯诊断高度仍 500 ms），垂速截止 0.07957747 Hz（→2000 ms）；中位死区 30 杆量；中位高度 P=0.15 s⁻¹，目标垂速=P×e_z 直接送入 PI，不做 100/50 裁剪（bit0/1 不置位）；历史锁存回退仍 100/50；离中满杆上升 1500 mm/s、下降 500 mm/s；共用垂速 P=4、I=0.10 s⁻²；积分限幅 2571632 Q16（约 4g 状态行程，a_cmd 仍夹 2g）；取消固定悬停 PWM 176 和切入过渡，基础总油门取切入前实际手动油门 |
| 主机回归 | 通过：新版 `k3_hover166`（中位 10 m 误差目标约 ±1499 mm/s、越过旧 -0.10/+0.05 且 bit0/1 不置位；中位锁高一次、满杆 1500/500、离中高度误差不参与、回中只锁一次、切换积分/总油门连续、实际 PWM 60/330 积分冻结和反向恢复、K6 bit6/PWM）、`baro64_fc_default/height/vz`（默认与改动前一致，临时高度/垂速截止频率各自响应变化）、`baro64_k3_flow`、历史 `k3_cascade` 仍 100/50、纯 P、电机诊断、离线回放、完整 `run_key_regression.ps1` |
| TC32 构建 | 通过；从 `2e3f0ba` 独立重建 BIN/ELF 逐字节一致，map 因路径 SHA 不同；中位去限幅后 BIN/ELF/map 为本版同次构建，Baro64Est.o 无软浮点符号 |
| IDE 验收（中位去限幅前） | 临时 `C_K3_HOLD_STICK_VZ_UP_MM_S=1400` 增量 Build 重编 84 文件，K3Hold.o 为 1400 Q16，实际目标 1400；恢复 1500/500 后再重编 84 文件 |
| RAM | `.bss` 2154 字节（0x841470–0x841CDA）；链接上限 0x841DA8，余量 206 字节 |
| 板测 | 待测；第一轮拆桨，中位短按检查锁高/首拍连续；中位较大高度误差时 K6 target_vz 可超过旧 100/50 且 bit0/1 不置位；上推/下拉、回中只锁一次、第二次按键平滑退出 |
| 旧固定 176/500 版 | `git show f326e1c:firmware_delivery/versions/hover166/`（源码 `851c03d`） |
| 175 基准版 | `git show dbaccc0:firmware_delivery/versions/hover166/`（源码 `daeccdb`） |
| 166 基准 0.5 秒版 | `git show d20fdd8:firmware_delivery/versions/hover166/`（源码 `1339488`） |
| 166 基准 2 秒版 | `git show a9f2f36:firmware_delivery/versions/hover166/`（源码 `a22e651`） |
| 旧快过渡版 | `git show 3dd0c49:firmware_delivery/versions/hover166/`（4 单位/拍） |

## 历史回退：K3 锁存油门 P–PI（已归档）

```text
versions/cascade_pi/Robin_24G_Car_baro64_k3_cascade_pi.bin
versions/cascade_pi/Robin_24G_Car_baro64_k3_cascade_pi.elf
versions/cascade_pi/Robin_24G_Car_baro64_k3_cascade_pi.map
versions/cascade_pi/BARO64_K3_CASCADE_PI.md
```

| 项目 | 值 |
|---|---|
| 源码 | 原 BIN/ELF/map 的精确源码提交待确认；a1d923c 是重建参考 |
| 构建开关 | `-DC_BARO64_K3_CASCADE=1 -DC_FLIGHT_BARO_EN=1 -DC_BARO_SAMPLE_HZ=64 -DFLIGHT_TUNING_GROUP=1` |
| 字节数 | BIN 33220 / ELF 160911 / map 303159 |
| 交付 BIN SHA256 | `7AB64926B362B6398C565C82B9033D8B1B97445DD236E9FED3A8B9030E7403D2` |
| a1d923c 重建 BIN | `90FA0528718CB6820FAA6B490EC8C794380630937E3A1F9DE69ADF70895826E2`，同为 33220 字节 |
| 交付与重建差异 | 118 个字节不同（首个差异偏移 17556）；保留原 BIN/ELF/map |
| 烧录地址 | `0x4000` |
| 关键参数 | 高度 τ=3000 ms，垂速 τ=2000 ms；高度 P=0.15 s⁻¹；垂速 P=3、I=0.10 s⁻²；上升/下降目标 100/50 mm/s；修正限幅 40、每拍 1 单位 |
| 主机回归 | 通过：`k3_cascade`、`baro64_k3_cascade_flow`、完整回归 |
| TC32 构建 | 原镜像保留；a1d923c 独立重建 BIN 同为 33220 字节、118 字节不同（7AB6... vs 90FA...），行为回归通过。差异来自共享 K3 源码的 K6 `base_pwm`/悬停分支。 |
| 板测 | 待测 |

## 诊断：64 Hz 纯气压高度/垂速

```text
versions/baro64_est_diag/Robin_24G_Car_baro64_est_diag.bin
versions/baro64_est_diag/Robin_24G_Car_baro64_est_diag.elf
versions/baro64_est_diag/Robin_24G_Car_baro64_est_diag.map
versions/baro64_est_diag/BARO64_EST_DIAG.md
```

| 项目 | 值 |
|---|---|
| 源码 | a1d923c |
| 构建开关 | `-DC_BARO_RATE_DIAG=1 -DC_BARO64_EST_DIAG=1 -DC_FLIGHT_BARO_EN=1 -DC_BARO_SAMPLE_HZ=64 -DFLIGHT_TUNING_GROUP=1` |
| 字节数 | BIN 33300 / ELF 162062 / map 315910 |
| SHA256 | BIN `3B66D2947F1F7B4E5570AFEAAD6A847DB8D79EA0433976054335EB63FAD67207` |
| map 来源 | 2026-12-06 从 a1d923c 按清单开关重建；BIN/ELF 与交付件逐字节一致，map 采用本次重建 |
| 旧 map | `git show 14dd6c8:firmware_delivery/versions/baro64_est_diag/Robin_24G_Car_baro64_est_diag.map` |
| 烧录地址 | `0x4000` |
| 关键参数 | 压力 64 Hz/OSR8，温度 1 Hz/OSR1，零点 8000 ms/至少 32 样本，高度 τ=500 ms，垂速 τ=2000 ms |
| 主机回归 | 通过：`baro64_est`、`baro64_q16`、`baro64_b6_overflow`、`baro64_ui`、完整回归 |
| TC32 构建 | 通过；从 a1d923c 独立重建 BIN 一致 |
| 板测 | 已有 2026-12-05 64 Hz 抬放记录（见 `../docs/EXPERIMENTS.md`）；本镜像待板测 |

## 诊断：64 Hz 气压计电机诊断（PM/MK）

```text
versions/baro64_motor_diag/Robin_24G_Car_baro64_motor_diag.bin
versions/baro64_motor_diag/Robin_24G_Car_baro64_motor_diag.elf
versions/baro64_motor_diag/Robin_24G_Car_baro64_motor_diag.map
versions/baro64_motor_diag/BARO64_MOTOR_DIAG.md
versions/baro64_motor_diag/BARO64_MOTOR_DIAG_BENCH.md
```

| 项目 | 值 |
|---|---|
| 源码 | `048e769` |
| 构建开关 | `-DC_FLIGHT_CONTROL_EN=1 -DC_BARO64_MOTOR_DIAG=1 -DC_BARO64_EST_DIAG=1 -DC_BARO_RATE_DIAG=1 -DC_FLIGHT_BARO_EN=1 -DC_BARO_SAMPLE_HZ=64 -DC_BARO_OSR=8 -DC_BARO_TEMP_SAMPLE_HZ=1 -DC_BARO_TEMP_OSR=1 -DFLIGHT_TUNING_GROUP=1` |
| 字节数 | BIN 34388 / ELF 164042 / map 313038 |
| SHA256 | BIN `570FC0E71843F383BB34887E6DFA751F302FC0BE034167F9C6579DE03A519252` |
| 烧录地址 | `0x4000`（结束 `0xC654`，应用区剩余 10668 字节） |
| 关键参数 | 压力 64 Hz/OSR8，温度 1 Hz/OSR1，零点 8000 ms；B6 高度 τ=3000 ms、垂速 τ=2000 ms；每个新压力样本发 PM（tick/序号/0.1 Pa/控制拍/四路安全后 PWM/HB/h/vz/age/drop/flags）；K3 短按只发 MK；手动油门，K3 不参与混控；PM 帧典型 67 字节，UART 96 字节 |
| 主机回归 | 通过：`baro_motor_diag`、`baro64_est`、`baro64_q16`、`baro64_b6_overflow`、K3 系列、`baro64_ui`、`test_baro_motor_diag_monitor.py`、`test_replay_k3_motor.py`、完整 `run_key_regression.ps1` |
| TC32 构建 | 通过；从 `048e769` 独立重建 BIN/ELF 逐字节一致，map 因路径 SHA 不同 |
| RAM | `.bss` 2342 字节（0x841470–0x841D96）；链接上限 0x841DA8，余量 18 字节 |
| 板测 | 待测；第一轮拆桨，固定机身，按 [台架说明](versions/baro64_motor_diag/BARO64_MOTOR_DIAG_BENCH.md) 做停桨/分档/恢复和可选无桨对照 |
| 离线回放 | `python tools/replay_k3_motor.py --csv <CSV>`；固定 176/500 ms/P=4，old 旧 ±40 与 new 去限幅对比，台架 PWM 与请求 PWM 分列 |

## 诊断：64 Hz 气压低通（BHL，cm）

```text
versions/baro64_bhl_diag/Robin_24G_Car_baro64_bhl_diag.bin
versions/baro64_bhl_diag/Robin_24G_Car_baro64_bhl_diag.elf
versions/baro64_bhl_diag/Robin_24G_Car_baro64_bhl_diag.map
versions/baro64_bhl_diag/BARO64_BHL_DIAG.md
```

| 项目 | 值 |
|---|---|
| 源码 | `6fa1c2a`（BHL 系数移入 FlightTuning + IDE 切 BHL） |
| 构建开关 | `-DC_FLIGHT_CONTROL_EN=1 -DC_BARO64_BHL_DIAG=1 -DC_BARO64_EST_DIAG=1 -DC_FLIGHT_BARO_EN=1 -DC_BARO_SAMPLE_HZ=64 -DC_BARO_OSR=8 -DC_BARO_TEMP_SAMPLE_HZ=1 -DC_BARO_TEMP_OSR=1 -DFLIGHT_TUNING_GROUP=1` |
| 字节数 | BIN 31860 / ELF 159361 / map 300973 |
| SHA256 | BIN `21ACD680AFDC9BBCEE010367D7E8DFA4D3CD1B730483747CD14302B2FEDD5F2E` |
| 烧录地址 | `0x4000`（结束 `0xBC74`，应用区剩余 13196 字节） |
| 关键参数 | 压力 64 Hz/OSR8，温度 1 Hz/OSR1；复用 Baro64Est 零点/未滤波 HB；5/10/20 Hz 三路并联一阶低通，数字 −3 dB Q16 alpha 25036/39182/51118；系数入口 `FlightTuning.h` 的 `C_BARO64_BHL_ALPHA5/10/20_Q16`；BHL 高度 cm（内部 Q16 米），压力 0.1 Pa；UART 128 字节，测试最坏帧 72 字节；BHL 64 Hz + B6 10 Hz；IDE `Robin_24G_Car_Flash` 已切 BHL，当前 IDE BIN 31860 字节 SHA `A0AE4228A961BF554EDE2030FBCB5D87C626B1FB9DD312A2454975222B799F4B`；`makefile.targets` 补 BHL 对象/ELF 前置条件 |
| 主机回归 | 通过：`baro64_bhl`（cm 帧/单位/valid/tx_drop、阶跃 h5=39<h10=55<h20=68 cm、5 Hz 0.7070/−3.01 dB、10 Hz 0.7070/−3.01 dB、20 Hz 0.6950/−3.16 dB、最坏帧 72 B）、`test_baro_bhl_monitor.py`（五子图/CSV/gap）、完整 `run_key_regression.ps1`；IDE 临时 5 Hz 25036→26000 重编 85 文件、对象 0x6590，恢复 25036 后 0x61CC |
| TC32 / IDE 构建 | 通过；从 `6fa1c2a` 独立重建 BIN/ELF 与交付件逐字节一致，map 因路径；IDE `Robin_24G_Car_Flash` Clean+Build 85 文件通过，IDE BIN 31860 字节 SHA `A0AE4228A961BF554EDE2030FBCB5D87C626B1FB9DD312A2454975222B799F4B`；`makefile.targets` 补 BHL 对象/ELF 前置条件 |

## 诊断：200 Hz BHL 高度/单路垂速（cm、cm/s，待板测）

```text
versions/baro64_bhl200_diag/Robin_24G_Car_baro64_bhl200_diag.bin
versions/baro64_bhl200_diag/Robin_24G_Car_baro64_bhl200_diag.elf
versions/baro64_bhl200_diag/Robin_24G_Car_baro64_bhl200_diag.map
versions/baro64_bhl200_diag/BARO64_BHL200_DIAG_REPLAY.png
versions/baro64_bhl200_diag/BARO64_BHL200_DIAG.md
```

| 项目 | 内容 |
|---|---|
| 定位 | 200 Hz 高度/单路垂速诊断，用于选 K3 高度滤波档位；手动油门，不接控制 |
| 源码 | `4384e6f`（BHL200 + 单份垂速 + 12 字段帧 + 六子图/离线回放） |
| 构建开关 | `-DC_FLIGHT_CONTROL_EN=1 -DC_BARO64_BHL200_DIAG=1 -DC_BARO64_EST_DIAG=1 -DC_FLIGHT_BARO_EN=1 -DC_BARO_SAMPLE_HZ=64 -DC_BARO_OSR=8 -DC_BARO_TEMP_SAMPLE_HZ=1 -DC_BARO_TEMP_OSR=1 -DFLIGHT_TUNING_GROUP=1`；通道默认 `C_BARO64_BHL200_VZ_HEIGHT_CH=0`（5 Hz） |
| 关键参数 | 压力 64 Hz/OSR8；5/10/20 Hz 高度在 200 Hz 每 5 ms 并行，Q16 alpha 9509/17546/29877；选一路按实际 dt 差分；唯一垂速低通 0.07957747 Hz（τ=2000 ms，5 ms α=163/65536，Q16+余数）；首个有效/恢复高度对齐 HB、垂速清零；BHL 12 字段 `BHL,seq,tick,p,hb,h5,h10,h20,vz_cm_s,vz_ch,valid,tx_drop`；高度 cm、垂速 cm/s，向上为正；UART 128 B，主机帧 52 B |
| 离线回放 | 同一份 `data/logs/baro_bhl_20261207_150547.csv`：原始 HB 按实际 `rel_s`，5 ms 网格；三档高度并行，垂速三档分别重新初始化同一垂速滤波；高度叠 K3 0.05305165 Hz 基准。延迟 5 Hz 13.3 ms / 10 Hz 5.0 / 20 Hz 5.0 / K3 1985.0；静置波动 17.54/17.89/18.23/11.08 cm（原始 18.81）。离线首选 5 Hz；最终以板上数据决定 |
| 主机回归 | 通过：`baro64_bhl200` ch0/ch1/ch2（压力样本间高度+垂速 5 ms 推进、200 Hz 阶跃顺序、三档高度 −3 dB、匀速抬升、valid/恢复/垂速清零、tx_drop、帧 52 B）、`test_baro_bhl_monitor.py`（10/12 字段、六子图、单路垂速）、完整 `run_key_regression.ps1`；BHL64 用例按已交付系数 25036/39182/51118，工作区 BHL64 调参保留 |
| TC32 构建 | 通过；BIN 32452 B SHA `1708EF58FC9DB7AC9B44F1D9D45B7785E20F7834BCE1B6B2143ED40CCAFB1F8E`，ELF 160595 B，map 302618 B；BSS 2134 B，BIN 末 0xBEC4，0x4000 下余 12604 B；回放图 SHA `807DBA41B5A705101A23814CF45CAFBCB841729F8B50603D00B36F4FACA31929` |
| 板上 | 待用户烧录 0x4000、COM14 采六子图/CSV，并做静止、抬放、匀速抬升；拿到实测 CSV 后再决定 K3 用哪档 |
| RAM | `.bss` 2090 字节（0x841470–0x841C9A）；链接上限 0x841DA8，余量 270 字节 |
| 采集命令 | `python tools/baro_bhl_monitor.py --port COM14 --csv data/logs/baro_bhl.csv` |
| 示例帧 | `BHL,3,00003000,1013250,85,39,55,68,1,0` |
| 板测 | 待测；烧录 0x4000、COM14 打开五子图，确认零点前后 valid、四路同向、5/10/20 依次更快、tx_drop/seq；改 FlightTuning 的 Q16 系数后 IDE Build 重新生成 |

## 辅助固件

| 用途 | 文件 | 适用设备 | 烧录地址 | 字节 | SHA256 |
|---|---|---|---|---:|---|
| 无 OTA bootloader | `auxiliary/Robin_24G_Bootloader_no_ota.bin` | Robin_24G Car 主板 | `0x0` | 6844 | `4BA1B269A24779D664360B1F405374975241E86E7D90291CB904EBB41D014096` |
| 遥控器恢复 | `auxiliary/Robin_24G_Remote_logkey.bin` | Robin_24G 遥控器 | `0x0` | 19880 | `C11CD83F5D19AFE5289DE60561A4D338B5290BB64974B407EA9C57596DE96F09` |
| 六轴校准维护 | `auxiliary/Robin_24G_Car_maint_269a.bin` | Robin_24G Car 主板 | `0x4000` | 17716 | `F8E59BD29D35C2D8138F9CE60D5202C32907DFB50C7B469EFF60DF123B5C5C38` |

六轴维护镜像使用 `-DC_MAINT_269A_EN=1`，默认输出 `0x269A` 二进制六轴帧，
约 100 Hz；校准脚本见 `manifest.json` 和 `tools/README.md`。

## 历史与归档

- [history/INDEX.md](history/INDEX.md)：旧 K3 纯 P、旧 AutoAlt、退役 4 Hz
  原始气压诊断和 `README_DETAIL.md` 的现存路径与 Git 恢复方法。
- [archive/](archive/)：更早的飞行、400 Hz、姿态、地面气压诊断镜像；
  逐项字节数和 SHA256 见 `manifest.json` 的 `archive` 数组。
- `../firmware_baseline/`：出厂原始镜像，保持原路径。

## 校验

```powershell
python firmware_delivery\verify_hashes.py
python firmware_delivery\test_verify_hashes.py
```

校验覆盖当前候选、回退、诊断的 BIN/ELF/map，以及辅助固件、历史镜像、
归档镜像、原始基线和本机烧录目录副本。历史恢复件如不在当前树，先按
`history/INDEX.md` 或 `manifest.json` 的 `source_note` 恢复，再核对。
