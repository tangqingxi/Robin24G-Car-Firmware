# 桨风压力测量数据

本目录存放固定高度、带桨、多 PWM 档位的全新原始采集数据。旧 PM 日志、
旧试验表和旧补偿结果都不作为本轮标定输入。

## 采集命令

```powershell
python tools\uart_sensor_monitor.py --baro-comp --port COM14
```

- 默认保存到 `data\logs\baro_comp_<时间>.csv`。
- 采集完成后把该 CSV 移到 `raw/`，按轮次改名：
  `baro_pwm_YYYYMMDD_HHMMSS_roundNN.csv`。
- 如希望直接写入 `raw/`，可再加可选参数：
  `--csv data\experiments\baro_pwm_measurement\raw\baro_pwm_YYYYMMDD_HHMMSS_round01.csv`。
- 采集时不要打开其他串口工具，避免抢占 COM14。
- 采集完成后保持窗口关闭，工具会保存完整 CSV。

## 固件

- 测量分支：`feat/baro-pwm-measurement`。
- 测量 BIN：`firmware_delivery/versions/baro_pwm_measurement/Robin_24G_Car_Flash.bin`。
- 构建开关：`-DC_BARO_PWM_MEASURE=1`。
- 测量固件只在基线遥测上追加 PM 帧，不改取零、HB、估计、控制或 K3。

## PM 帧与 CSV 字段

PM 帧：

```text
PM,sample_tick,seq,p_01pa,ctrl_tick,pwm0,pwm1,pwm2,pwm3,
   hb_mm,h_mm,vz_mm_s,age_us,drop,flags,raw_temp,temp_tick
```

CSV 列与单位：

| CSV 列 | 含义 |
|---|---|
| `tick` | 压力样本板端 tick（十六进制帧转整数） |
| `seq` | 压力样本序号 |
| `p_01pa` | LPC2623 芯片温补后的压力，单位 0.1 Pa |
| `pm_ctrl_tick` | 消费该压力样本并锁存 PWM 的控制拍 tick |
| `pm_age_us` | `ctrl_tick - sample_tick`，微秒，检查换档对齐 |
| `pwm0..pwm3` | FlightSafety 之后的四路实际 PWM |
| `hb_mm` | 气压高度 HB，mm，向上为正 |
| `h_mm` / `vz_mm_s` | 当前估计高度/垂速，mm、mm/s，向上为正 |
| `temp_raw` | LPC2623 原始温度计数；1 Hz 更新 |
| `temp_tick` | 该温度样本的板端 tick |
| `pm_drop` | 累计丢 PM 帧数 |
| `est_flags` | 低 4 位 HB 状态；bit4 已解锁；bit5 温度 tick 有效 |
| `rel_s` | 上位机按同一板端时钟展开的相对时间，处理 tick 回绕 |

- 相对压力只在界面显示，CSV 保留原始 `p_01pa`。
- B6 仍保留 HB 和温补压力；K6 仍保留估计高度、垂速和模式。
- `temp_raw` 是 LPC2623 原始计数，不是摄氏度；温度配置为 1 Hz。

## 每轮记录模板

```text
CSV 文件名：
固件版本 / BIN SHA256：
带桨状态：带桨 / 拆桨
固定高度和姿态：
K3 状态：关闭 / 开启
冷机或热机：
档位顺序（例如）：停桨 20 s → 60 PWM → 140 → 190 → 回 0
60 档电机是否持续转动：
负载下电池电压（可选）：
备注：
```

## 烧录后短采检查

1. 烧录 `0x4000`，停桨静置，等 HB 零点就绪。
2. 升到低档（建议 60 PWM），再回 0；确认四路 PWM 随操作变化。
3. 确认压力和 HB 同步有数据，温度 `temp_tick` 约每秒更新。
4. 关闭窗口保存一份完整 CSV，检查 PM 序号、`pm_drop` 和实际压力帧率。

实测压力帧率、温度更新率和丢帧率以板上采集为准；主机回归只验证解析、
CSV 落盘和模拟帧时序。
