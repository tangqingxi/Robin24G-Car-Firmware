# 64 Hz 气压低通 UART 诊断（BHL，cm）

## 镜像

```text
firmware_delivery\versions\baro64_bhl_diag\Robin_24G_Car_baro64_bhl_diag.bin
firmware_delivery\versions\baro64_bhl_diag\Robin_24G_Car_baro64_bhl_diag.elf
firmware_delivery\versions\baro64_bhl_diag\Robin_24G_Car_baro64_bhl_diag.map
```

烧录地址 `0x4000`。这是独立诊断构建；现有 K3、baseline 和历史归档不改动。

## 构建开关

```text
C_FLIGHT_CONTROL_EN=1
C_BARO64_BHL_DIAG=1
C_BARO64_EST_DIAG=1
C_FLIGHT_BARO_EN=1
C_BARO_SAMPLE_HZ=64
C_BARO_OSR=8
C_BARO_TEMP_SAMPLE_HZ=1
C_BARO_TEMP_OSR=1
FLIGHT_TUNING_GROUP=1
```

压力 64 Hz / OSR8、温度 1 Hz / OSR1，手动飞控和 B6 估计器沿用现有实现。
BHL 输出只接 UART，不接 K3 控制；本构建没有启用 BR/BC，以留出 RAM。

## 四路高度

- 复用 `Baro64Est` 的起始零点、未滤波 HB 和符号：气压降低时 HB 为正。
- 每个新压力样本把同一个 HB 同时送入 5/10/20 Hz 三个并联一阶低通。
- 内部全部 Q16 米；UART 打包时按对称舍入转整 **cm**（不是 mm）。
- 零点后首个有效样本把三路统一初始化为同一 HB；重复 tick/seq 跳过；
  超时恢复（B6 flags bit3）时三路重新对齐。
- 前零点样本仍发 BHL，`valid=0`，三路输出 0；首个有效样本起 `valid=1`。

## 数字 −3 dB 系数

标称 `fs=64 Hz`，按数字一阶低通
`|H(e^jw)|=1/sqrt(2)` 计算：

```text
w = 2*pi*fc/fs
b = 2 - cos(w) - sqrt((2-cos(w))^2 - 1)
alpha = 1 - b
```

| 档位 | 截止 | Q16 alpha | alpha 实值 |
|---|---:|---:|---:|
| 5 Hz | 5 Hz | 25036 | 0.382019 |
| 10 Hz | 10 Hz | 39182 | 0.597870 |
| 20 Hz | 20 Hz | 51118 | 0.779999 |

20 Hz 已接近 64 Hz 奈奎斯特，必须用上面的数字域系数，不能直接套
低频模拟近似。逐样本只用 Q16 整数增量和余数，没有软浮点。

## 调参入口与 IDE

三路 Q16 系数在 `FlightTuning.h` 的“64 Hz BHL 气压低通诊断”区：

```c
C_BARO64_BHL_ALPHA5_Q16   25036
C_BARO64_BHL_ALPHA10_Q16  39182
C_BARO64_BHL_ALPHA20_Q16  51118
```

改截止频率后按上面的数字 −3 dB 公式重算 Q16；`FlightTuning.h` 注释里有
可直接运行的换算命令。5/10/20 是通道名；如果改变名义截止频率，UI 标签、
BHL 字段名/CSV 和测试期望也要同步。

IDE 工程 `TC_PLATFORM_SDK_122X` 的 `Robin_24G_Car_Flash` 配置已切到
BHL 构建宏。打开工程后 Clean + Build，生成：

```text
telink_b85m_platform_src1015\project\tlsr_tc32\tc122x\Robin_24G_Car_Flash\Robin_24G_Car_Flash.bin
```

当前正式 IDE BIN：31860 字节，SHA256
`A0AE4228A961BF554EDE2030FBCB5D87C626B1FB9DD312A2454975222B799F4B`。

如果 IDE 自动生成的 `subdir.mk` 漏掉 `BaroBhlDiag.c`，`makefile.targets`
会持久补入 `BaroBhlDiag.o` 和 ELF 前置条件；`BaroBhlDiag_Init` /
`BaroBhlDiag_OnSample` 的 undefined reference 由此修复。
`makefile.targets` 已把 `FlightTuning.h` 作为所有对象的依赖；改上面任一
Q16 系数后点 Build 会重编全部 85 个文件。验收时把 5 Hz 系数临时改为
26000，增量 Build 后 `BaroBhlDiag.o` 出现 `0x00006590`；恢复 25036 后
回到 `0x000061CC`，IDE BIN 回到上述 SHA。

## BHL 帧

```text
BHL,seq,pressure_tick,p_01pa,hb_cm,h5_cm,h10_cm,h20_cm,valid,tx_drop
```

| 字段 | 说明 |
|---|---|
| `seq` | 压力样本序号；跳变表示丢帧 |
| `pressure_tick` | 板端采样时间戳，十六进制 |
| `p_01pa` | 芯片温补压力，0.1 Pa |
| `hb_cm` | 未滤波 HB，cm，向上为正 |
| `h5_cm` / `h10_cm` / `h20_cm` | 三路一阶低通高度，cm |
| `valid` | 零点/有效标志：1=三路已对齐，0=零点前或失效 |
| `tx_drop` | BHL 非阻塞发送累计丢帧数 |

示例（85 cm 阶跃后的首拍）：

```text
BHL,3,00003000,1013250,85,39,55,68,1,0
```

## UART 带宽

- 沿用 COM14 115200 8N1。
- 主机测试最坏帧长 72 字节（最大 hb/压力/seq/tick）；含 10 位 `tx_drop`
  的理论余量约 82 字节，`UART_DATA_LEN` 留 128 字节。
- BHL 每样本一帧，64 Hz 约 4.6 kB/s；B6 10 Hz 约 0.8 kB/s；
  合计约 5.4 kB/s，低于 11.52 kB/s 上限。
- 发送忙时直接丢本帧并累加 `tx_drop`；`seq` 跳变和 `tx_drop` 可核对。

## COM14 采集与五子图界面

```powershell
python tools/baro_bhl_monitor.py --port COM14 --csv data/logs/baro_bhl_20261207.csv
```

界面固定五行，时间轴都用 `pressure_tick`，高度单位 cm、向上为正：

1. 四路叠加：HB / 5 Hz / 10 Hz / 20 Hz 同轴对比；
2. HB 单独；
3. 5 Hz 单独；
4. 10 Hz 单独；
5. 20 Hz 单独。

状态栏显示 seq、valid、tx_drop、记录数、seq 跳变和丢失数。关窗保存
CSV，字段：

```text
recv_s,recv_epoch,rel_s,seq,pressure_tick,p_01pa,
hb_cm,h5_cm,h10_cm,h20_cm,valid,tx_drop,gap
```

`tools/uart_sensor_monitor.py --baro-comp` 保持原样，不改旧 B6/PM/K6 的
mm 字段。仓库没有 `URAT.py`，本功能落在新建的
`tools/baro_bhl_monitor.py`。

## 主机验证

- 阶跃：85 cm 阶跃首拍 `h5=39 cm < h10=55 cm < h20=68 cm`，慢到快。
- 正弦 −3 dB：
  - 5 Hz：增益 0.7070，−3.01 dB；
  - 10 Hz：增益 0.7070，−3.01 dB；
  - 20 Hz：增益 0.6950，−3.16 dB（接近奈奎斯特 + Q16 量化，约 −3 dB）。
- BHL 帧：字段顺序、`p_01pa` 0.1 Pa、高度 cm、valid、tx_drop、重复跳过、
  超时恢复、最坏帧长。
- UI：`test_baro_bhl_monitor.py` 验证解析/CSV/gap 和五子图（四路叠加 +
  HB/5/10/20 分图）。
- 完整 `run_key_regression.ps1` 通过。

## 构建结果

```text
BIN：31860 字节
SHA256：21ACD680AFDC9BBCEE010367D7E8DFA4D3CD1B730483747CD14302B2FEDD5F2E
ELF：159361 字节
map：300973 字节（与 BIN/ELF 同次构建）
烧录地址：0x4000
结束地址：0x4000 + 31860 = 0xBC74
应用区上限 0xF000，剩余 13196 字节

text 31368 / data 408 / bss 2090
.bss 起始：0x841470
.bss 结束：0x841C9A
链接上限（预留 600 字节栈）：0x841DA8
实际链接余量：0x10E = 270 字节
```

从源码提交 `6fa1c2a` 独立重建 BIN/ELF 与交付件逐字节一致；map 因
构建目录绝对路径不同会有 SHA 差异。默认系数下 BIN/ELF 与上一版相同，
map 为本版同次构建；IDE 用同一源码生成 `Robin_24G_Car_Flash.bin`。

## 板测

1. 烧录 `0x4000`，接 COM14，运行上面的监视命令；
2. 上电静置，确认零点前 BHL `valid=0`，零点后 `valid=1`、三路对齐；
3. 缓慢抬放机身，确认四路曲线同向、5/10/20 Hz 依次更快；
4. 快速抬放/敲击，观察 20 Hz 响应和 `tx_drop`、`seq` 跳变；
5. 确认 B6 原有 mm 帧和 K3 候选固件不受影响。
