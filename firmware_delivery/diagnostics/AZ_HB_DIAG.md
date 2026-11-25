# az 与 hb 同步诊断

## 镜像

```text
firmware_delivery\diagnostics\Robin_24G_Car_azhb_diag.bin
```

```text
28740 字节
SHA256 C8ABDFF3ACAB60BCED5607CAB156F020391A7480475238C9B572D711212962A3
烧录地址 0x4000
```

构建开关：

```text
-DC_FLIGHT_BARO_EN=1
-DC_AZ_HB_DIAG=1
-DC_FLIGHT_TIMING_DIAG=1
-DC_FLIGHT_CONTROL_EN=1
```

气压只在诊断镜像中开启，日常基线仍为关闭。

## 诊断块

两个块连续，可一次读取：

```text
Address: 0x841944
Length:  0x00000064
mem 0x841944 0x64
```

`g_flight_timing` 从 `0x841944` 开始；`g_az_hb_diag` 从 `0x84196C` 开始。

### 控制耗时

相对 `0x841944`：

| 偏移 | 字段 |
|---:|---|
| `+0x00` | timing magic `0x54494D47` |
| `+0x10` | `ctrl_max_ticks` |
| `+0x14` | `remain_min_ticks` |
| `+0x18` | `missed_ticks` |

这些字段由现有 `FlightTiming` 输出，统计控制拍入口到 PWM 写完的最大耗时、写完后的最小余量和漏拍数。

### az

相对 `0x84196C`：

| 偏移 | 字段 | 含义 |
|---:|---|---|
| `+0x00` | magic | `0x415A4842` ("AZHB") |
| `+0x04` | `az_updates` | IMU 有效样本更新次数 |
| `+0x08` | `az_valid` | 最近一拍 az 有效 |
| `+0x0C` | `az_invalid` | 姿态未就绪或重复 tick 次数 |
| `+0x10` | `az_dropped` | IMU 读失败次数 |
| `+0x14` | `az_tick` | 最近有效 IMU 样本 tick |
| `+0x18` | `az_mm_s2` | NED 向下为正的垂直加速度 |

### hb

| 偏移 | 字段 | 含义 |
|---:|---|---|
| `+0x1C` | `hb_updates` | 新气压样本更新次数 |
| `+0x20` | `hb_valid` | 最近气压高度有效 |
| `+0x24` | `hb_invalid` | 新样本但零点未建立或过期 |
| `+0x28` | `hb_tick` | 最近气压样本 tick |
| `+0x2C` | `hb_mm` | 相对高度，mm |
| `+0x30` | `hb_seq` | 气压样本序号 |
| `+0x34` | `hb_seen_seq` | 已记录序号 |
| `+0x38` | `hb_dropped` | 气压序号跳变数 |

## 记录频率

- `az`：随 200 Hz 控制拍的有效 IMU + 有效姿态更新，正常约 200 Hz；
- `hb`：只在 `BaroMeasure` 收到新的 1 Hz 气压样本时更新，正常约 1 Hz；
- `az_dropped` 记录 IMU 读失败；
- `hb_dropped` 记录气压序号跳变；
- 两个模块都直接使用当前控制拍，不等待、不阻塞 200 Hz 调度。

## 采集步骤

1. 无桨烧录该诊断镜像。
2. 保持手动油门，先静置等待姿态就绪和气压零点建立。
3. 读取 `0x841944` 的 100 字节块。
4. 确认 `g_flight_timing` magic 为 `0x54494D47`，`g_az_hb_diag` magic 为 `0x415A4842`。
5. 记录 `az_updates`、`az_valid`、`az_dropped`、`az_tick`、`az_mm_s2`。
6. 记录 `hb_updates`、`hb_valid`、`hb_invalid`、`hb_tick`、`hb_mm`、`hb_seq`、`hb_dropped`。
7. 读取 `ctrl_max_ticks`、`remain_min_ticks`、`missed_ticks` 判断是否影响 200 Hz。

`az` 和 `hb` 使用同一板端 tick 时基，但各自保留原始样本时间戳。

## 验收

```text
ctrl_max_ticks < 120000
missed_ticks 不增加
remain_min_ticks > 0
```

本轮只做观测，不把 az/hb 接入控制。
