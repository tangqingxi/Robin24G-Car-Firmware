# az / hb 同步采集诊断

## 镜像

```text
firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_azhb_diag.bin
```

```text
30628 字节
SHA256 97A727E8301F1B28B2A9D3C4517B3294CD55A309DAFF55953AB1DCD79B01E76F
烧录地址 0x4000
```

构建开关：

```text
-DC_FLIGHT_BARO_EN=1
-DC_AZ_HB_DIAG=1
-DC_FLIGHT_TIMING_DIAG=1
-DC_FLIGHT_CONTROL_EN=1
```

气压只在诊断镜像中开启，日常基线仍关闭。

## COM12 CSV

COM12 使用现有非阻塞 `UartTrySend`。发送忙时只增加 `tx_drop`，不等待，不阻塞控制拍。

从仓库根目录采集 60 秒：

```powershell
$p=New-Object System.IO.Ports.SerialPort COM12,115200,None,8,one; $p.ReadTimeout=500; $p.Open(); $w=[IO.File]::CreateText("$PWD\azhb.csv"); $end=(Get-Date).AddSeconds(60); while((Get-Date) -lt $end){ try { $w.WriteLine($p.ReadLine()) } catch {} }; $w.Close(); $p.Close()
```

CSV 行类型：

```text
AZ,tick,seq,value,valid,att_ready,imu_valid,zero_ready,pwm_max,full_max,remain_min,missed,az_drop,hb_drop,tx_drop
HB,tick,seq,value,valid,att_ready,imu_valid,zero_ready,pwm_max,full_max,remain_min,missed,az_drop,hb_drop,tx_drop
ST,tick,0,0,0,0,0,0,pwm_max,full_max,remain_min,missed,az_drop,hb_drop,tx_drop
```

- `AZ`：有效姿态和 IMU 更新后输出，目标约 200 Hz；
- `HB`：只在新的 1 Hz 气压样本到达时输出；
- `ST`：约 1 Hz 输出整拍统计；
- `az_drop`：IMU 读失败或缺样；
- `hb_drop`：气压序号跳变；
- `tx_drop`：串口忙导致的发送丢帧。

有效性：

- `AZ.valid=1` 仅当本拍 IMU 读取成功且 `att_updated=1`；
- 姿态未更新、IMU 读失败、超过 100 ms 间隔、重复 tick 均无效；
- `HB.zero_ready` 表示零点已建立；过期样本不输出有效 HB，并计入 `hb_invalid`。

## BDT 备用读取

两块连续：

```text
Address: 0x841BD4
Length:  0x0000008C
mem 0x841BD4 0x8C
```

`g_flight_timing` 位于 `0x841BD4`：

| 偏移 | 字段 |
|---:|---|
| `+0x10` | `ctrl_max_ticks`：PWM 写完最大耗时 |
| `+0x14` | `remain_min_ticks`：PWM 写完最小余量 |
| `+0x18` | `missed_ticks`：累计漏拍 |

`g_az_hb_diag` 位于 `0x841BFC`：

| 偏移 | 字段 |
|---:|---|
| `+0x00` | magic `0x415A4842` |
| `+0x04` | `az_updates` |
| `+0x08` | `az_valid` |
| `+0x0C` | `az_invalid` |
| `+0x10` | `az_dropped` |
| `+0x14` | `az_tick` |
| `+0x18` | `az_mm_s2` |
| `+0x1C` | `hb_updates` |
| `+0x20` | `hb_valid` |
| `+0x24` | `hb_invalid` |
| `+0x28` | `hb_tick` |
| `+0x30` | `hb_mm` |
| `+0x30` | `hb_seq` |
| `+0x34` | `hb_seen_seq` |
| `+0x38` | `hb_dropped` |
| `+0x3C` | `hb_zero_ready` |
| `+0x40` | `pwm_max_ticks` |
| `+0x44` | `full_max_ticks` |
| `+0x48` | `remain_min_ticks` |
| `+0x4C` | `missed_ticks` |
| `+0x50` | `missed_start` |
| `+0x54` | `uart_drop` |
| `+0x58` | `az_log_drop` | AZ 队列覆盖/丢帧 |
| `+0x5C` | `hb_log_drop` | HB 队列覆盖/丢帧 |
| `+0x60` | `st_log_drop` | ST 队列覆盖/丢帧 |

`full_max_ticks` 包含 PWM 之后的气压处理和 AZ/HB/ST 入队；它的统计口径比 `pwm_max_ticks` 更完整。

## 采集步骤

1. 无桨烧录镜像，连接 COM12，115200 8N1。
2. 平放静止，等待姿态就绪和气压零点建立。
3. 采集平放静止数据。
4. 倾斜静止，采集横滚/俯仰姿态数据。
5. 地面 → 桌面 → 地面缓慢移动，保持手动油门。
6. 停止采集，检查 CSV 的 `AZ/HB/ST` 行。
7. 用 `ST` 检查 `tx_drop`、`az_drop`、`hb_drop`，并读取 `pwm_max`、`full_max`、`remain_min`、`missed`。

## 记录频率与丢样

```text
az：约 200 Hz
hb：约 1 Hz
```

`az` 和 `hb` 共用板端 tick 时基，但各保留原始样本 tick 和序号。

## 验收

```text
AZ 只在 att_updated=1 的同一 IMU 拍有效
HB 只在新气压序号出现
串口忙时 tx_drop 增加，控制拍继续
full_max_ticks < 120000
missed 不增加
remain_min_ticks > 0
```

本轮只做观测，不把 az/hb 接入控制；油门保持手动。

## 一键 GUI 采集

```powershell
python "E:\泡沫纸飞机\code\tools\uart_sensor_monitor.py" --azhb --port COM12 --duration 60
```

窗口打开后自动采集，上下两图共用板端时间轴；CSV 自动写入 `E:\泡沫纸飞机\code\data\logs`。AZ/HB/ST 原始记录仍为 15 列；GUI CSV 另加本地接收时刻和共用相对时间列。
## 垂直滤波诊断镜像

```text
firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_vf_diag.bin
33668 字节
SHA256 0CEEFDDA8516FF8E3B1F4A125DA5C68BFCE2B13283C8931605D352982A8F5806
0x4000
```

BDT：

```text
mem 0x841B1C 0x9C
```

字段见 `tools/regression/VERTICAL_FILTER.md`；该镜像只读固定向量和滤波耗时，不烧录。