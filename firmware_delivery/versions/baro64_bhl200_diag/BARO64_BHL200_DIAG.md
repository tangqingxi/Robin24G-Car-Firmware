# 200 Hz BHL 高度/单路垂速诊断（cm、cm/s）

## 镜像

```text
firmware_delivery\versions\baro64_bhl200_diag\Robin_24G_Car_baro64_bhl200_diag.bin
firmware_delivery\versions\baro64_bhl200_diag\Robin_24G_Car_baro64_bhl200_diag.elf
firmware_delivery\versions\baro64_bhl200_diag\Robin_24G_Car_baro64_bhl200_diag.map
firmware_delivery\versions\baro64_bhl200_diag\BARO64_BHL200_DIAG_REPLAY.png
```

烧录地址 `0x4000`。这是独立诊断构建；现有 BHL64、K3、baseline
交付包均未改动。

## 处理链

```text
64 Hz 温补压力样本 → Baro64Est 原始 HB（样本间保持最近值）
  → 200 Hz 每 5 ms：5 / 10 / 20 Hz 三路高度低通并行
  → FlightTuning 选择一路高度
  → (本拍高度 − 上拍高度) / 实际 dt
  → 唯一一份垂速低通（200 Hz）
  → 每个新压力样本发一帧 BHL
```

- 压力仍 64 Hz / OSR8；温度 1 Hz / OSR1；手动飞控，不接 K3 控制。
- 三路高度都逐拍更新，但固件每次运行只维护 **一份** 垂速状态。
- 垂速通道由 `C_BARO64_BHL200_VZ_HEIGHT_CH` 选择：0=5 Hz，1=10 Hz，
  2=20 Hz；默认 0（5 Hz）。
- `dt` 取相邻控制拍的实际 tick 差，正常约 5 ms；跳拍时自动变长。
- 首个有效样本/超时恢复：三路高度对齐同一 HB，垂速清零；失效样本
  三路输出无效并等待下次对齐。

## 构建开关

```text
C_FLIGHT_CONTROL_EN=1
C_BARO64_BHL200_DIAG=1
C_BARO64_EST_DIAG=1
C_FLIGHT_BARO_EN=1
C_BARO_SAMPLE_HZ=64
C_BARO_OSR=8
C_BARO_TEMP_SAMPLE_HZ=1
C_BARO_TEMP_OSR=1
FLIGHT_TUNING_GROUP=1
```

本交付包为默认通道 `C_BARO64_BHL200_VZ_HEIGHT_CH=0`（5 Hz）。
需要比较 10/20 Hz 时重新构建，加：

```text
-DC_BARO64_BHL200_VZ_HEIGHT_CH=1    # 10 Hz
-DC_BARO64_BHL200_VZ_HEIGHT_CH=2    # 20 Hz
```

200 Hz 诊断与 64 Hz BHL、K3、AutoAlt、电机诊断互斥；未启用 BR/BC，以留 RAM。

## 200 Hz 数字系数

高度低通仍按数字一阶低通 -3 dB 定义：

```text
w = 2*pi*fc/200
b = 2 - cos(w) - sqrt((2-cos(w))^2 - 1)
alpha = 1 - b
```

| 高度档位 | Q16 alpha | alpha 实值 |
|---|---:|---:|
| 5 Hz | 9509 | 0.145089 |
| 10 Hz | 17546 | 0.267731 |
| 20 Hz | 29877 | 0.455887 |

三路 Q16 系数集中在 `FlightTuning.h` 的
“200 Hz 高度低通诊断”区：`C_BARO64_BHL200_ALPHA5/10/20_Q16`。

垂速低通：

```text
C_BARO64_BHL200_VZ_FC_HZ = 0.07957747   # τ = 2000 ms
alpha = dt / (tau + dt)
```

板端逐拍按实际 `dt` 生成 Q16 alpha；5 ms 时为 `163/65536`。
高度和垂速都只用 Q16 整数增量与余数，没有软浮点。

## BHL UART 帧

200 Hz 版在 64 Hz 版 10 字段基础上增加单份垂速和通道号：

```text
BHL,seq,pressure_tick,p_01pa,hb_cm,h5_cm,h10_cm,h20_cm,vz_cm_s,vz_ch,valid,tx_drop
```

- 高度仍是整 **cm**，向上为正；垂速是整 **cm/s**，向上为正。
- `vz_ch`：0=5 Hz，1=10 Hz，2=20 Hz。
- 每个新压力样本发一帧；该样本在首次参与 200 Hz 滤波后打包，
  因此帧里的 h/vz 已包含这一拍更新。
- 样本之间保持最近 HB，高度和垂速每 5 ms 继续推进。
- UART 仍非阻塞；忙时丢帧并累计 `tx_drop`。12 字段帧远小于
  `UART_DATA_LEN=128`（主机测试实测最大 52 字节）。

`tools/baro_bhl_monitor.py` 同时兼容 64 Hz 10 字段和 200 Hz 12 字段；
旧帧的 `vz_cm_s/vz_ch` 留空。

## COM14 采集

```powershell
python tools/baro_bhl_monitor.py --port COM14 --csv data/logs/baro_bhl200.csv
```

界面六子图：高度四路叠加、HB/5/10/20 Hz 分图、单路垂速图。
垂速标题显示当前选中高度档位。CSV 新增 `vz_cm_s`、`vz_ch` 两列。

## 同一份 BHL CSV 的离线回放

原始 CSV：`data/logs/baro_bhl_20261207_150547.csv`。

```matlab
addpath('tools');
plot_baro_bhl200('data/logs/baro_bhl_20261207_150547.csv');
```

回放规则：

- 原始 HB 按压力样本实际 `rel_s` 画；`valid=0` 留空，`gap` 断线但保留样本。
- `pressure_tick` 在 24 MHz 下会回绕；监视器已展开为单调 `rel_s`，
  5 ms 网格直接按 `rel_s` 建立，样本之间保持最近 HB。
- 三路高度都在 200 Hz 更新；垂速对 5/10/20 三档分别重新初始化、
  各跑一遍同一份垂速滤波。
- 高度图叠原始 HB、5/10/20 Hz 和当前 K3 0.05305165 Hz 基准；
  垂速图叠三档对应的估计垂速。
- 原始 HB 12 位有效；回放窗内剔除非有限点。

### 延迟与静置波动

抬放窗：43–57 s、82–92 s、132–142 s；静置窗：60–78 s、96–108 s、
145–160 s。延迟为滤波相对原始 HB 的互相关滞后；波动为各静置窗
标准差的平均。

```text
通道      抬放平均延迟(ms)   静置高度波动(cm)   相对原始下降
原始             -              18.81              -
5 Hz           13.3            17.54             6.8%
10 Hz           5.0            17.89             4.9%
20 Hz           5.0            18.23             3.1%
K3 基准       1985.0            11.08            41.1%
```

**离线首选 5 Hz**：在三档中静置波动最小，延迟 13.3 ms 仍远小于
K3 基准的约 2 s；10/20 Hz 只快约 8 ms，但压噪更少。最终以板上
实测和 K3 闭环表现决定。回放图见 `BARO64_BHL200_DIAG_REPLAY.png`。

## 主机回归与 TC32

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools/regression/run_key_regression.ps1
```

`test_baro64_bhl200.c` 用真实 `BaroBhlDiag.c` 验证：

- 两次压力样本之间，高度和垂速都继续按 5 ms 推进；
- 200 Hz 阶跃响应顺序 5 Hz < 10 Hz < 20 Hz；
- 5/10/20 Hz 高度正弦 -3 dB（0.7100/0.7100/0.6900）；
- 匀速 20 cm/s 抬升方向为正，3 s 后垂速约 15 cm/s（2 s 低通尚未完全跟上）；
- 首个有效/恢复对齐、垂速清零、`valid=0` 帧、`tx_drop`；
- 通道 0/1/2 分别各跑一遍，每次重新初始化同一份垂速状态。

关键回归与 BHL64、K3 等用例全部通过。BHL64 用例按已交付系数
25036/39182/51118 编译；工作区的 BHL64 本地调参改动保留，不影响本包。

TC32 构建：

```text
BIN  32452 字节  SHA256 1708EF58FC9DB7AC9B44F1D9D45B7785E20F7834BCE1B6B2143ED40CCAFB1F8E
ELF 160595 字节  SHA256 297852F0B600F1F791B7E0AD3D3F4AA5A5B34A8DADCC876C7D9B5BE4B163BFDA
map 302618 字节  SHA256 A45FE739C0BCDBA5B2506C77F34EBB03F38996E4C7AA3C3E368D0780E0627E7F
BSS 2134 字节；BIN 末 0xBEC4，0x4000 偏移下仍余 12604 字节
源码提交 4384e6f636568f5da80efb8944ddbee5d7b84674
```

回放图 SHA256：
`807DBA41B5A705101A23814CF45CAFBCB841729F8B50603D00B36F4FACA31929`。

## 上板

1. 烧录 `Robin_24G_Car_baro64_bhl200_diag.bin` 到 `0x4000`。
2. COM14 运行上面的监视器，确认六子图、`vz_ch` 和垂速方向。
3. 手动完成静止、抬升、放下和匀速抬升，保存 CSV。
4. 用 `plot_baro_bhl200` 回放同一份实测 CSV，比较高度/垂速延迟与波动。
5. 默认 5 Hz；需要 10/20 Hz 时按上面的宏重建、重烧再采。
6. 拿到板上数据后再决定 K3 最终使用哪一档高度滤波。
