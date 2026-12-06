# 64 Hz 气压计电机诊断（PM/MK）

## 镜像

```text
firmware_delivery\versions\baro64_motor_diag\Robin_24G_Car_baro64_motor_diag.bin
firmware_delivery\versions\baro64_motor_diag\Robin_24G_Car_baro64_motor_diag.elf
firmware_delivery\versions\baro64_motor_diag\Robin_24G_Car_baro64_motor_diag.map
```

烧录地址 `0x4000`。现有 K3 悬停候选和锁存油门 P–PI 回退镜像不改动。

## 构建开关

```text
C_FLIGHT_CONTROL_EN=1
C_BARO64_MOTOR_DIAG=1
C_BARO64_EST_DIAG=1
C_BARO_RATE_DIAG=1
C_FLIGHT_BARO_EN=1
C_BARO_SAMPLE_HZ=64
C_BARO_OSR=8
C_BARO_TEMP_SAMPLE_HZ=1
C_BARO_TEMP_OSR=1
FLIGHT_TUNING_GROUP=1
```

`C_BARO64_MOTOR_DIAG` 只走正常手动飞控：手动油门和现有姿态控制参与混控，
K3 定高代码不进入混控。约束检查会拒绝与 K3、AutoAlt、旧垂直滤波诊断或
其他电机诊断同时开启。

## 采样与估计

- LPC2623：压力 64 Hz / OSR8，温度 1 Hz / OSR1。
- 每个新的有效温补压力样本进入 `Baro64Est`（与 B6 同源）。
- 电机诊断构建的 B6 使用实飞 K3 同样的滤波参数：
  - 高度低通 `C_BARO64_K3_HEIGHT_TAU_MS = 3000 ms`；
  - 垂速低通 `C_BARO64_VZ_TAU_MS = 2000 ms`；
  - 零点仍为开机静置 8000 ms、至少 32 个样本。
- 纯 64 Hz 诊断镜像的 B6 仍是 500 ms 高度低通，本镜像单独使用 3000 ms。

## PM 诊断帧

每个新有效压力样本尽量发一条 PM；控制拍末尾在 `FlightSafety_Apply`
之后取四路实际 PWM。非阻塞 `UartTrySend`，串口忙则保留待发帧到下一
控制拍重试；新样本到来前仍未发出，旧样本帧计入丢帧。

```text
PM,sample_tick_hex,seq,pressure_01pa,ctrl_tick_hex,
   pwm0,pwm1,pwm2,pwm3,hb_mm,h_mm,vz_mm_s,age_us,drop,flags
```

| 字段 | 说明 |
|---|---|
| `sample_tick` | BaroMeasure 新有效样本的板端 tick |
| `seq` | 压力样本序号 |
| `pressure_01pa` | 温补压力，单位 0.1 Pa；界面/CSV 换算 Pa 时除以 10 |
| `ctrl_tick` | 取四路 PWM 的控制拍 tick |
| `pwm0..3` | FlightSafety 处理后的四路实际输出 |
| `hb_mm` | B6 气压高度 HB，mm |
| `h_mm` | B6 滤波高度，mm，向上为正 |
| `vz_mm_s` | B6 估计垂速，mm/s，向上为正 |
| `age_us` | `ctrl_tick - sample_tick` 换算的微秒数；正常很小，重试时增大 |
| `drop` | 电机诊断累计丢样本帧数 |
| `flags` | 低 4 位 B6 状态（bit0 零点、bit1 有效、bit2 过期、bit3 恢复），bit4 已解锁 |

对齐方式：正常在样本被消费的同一控制拍末尾发送，PWM 与样本同拍；
若串口忙，帧保留到下一控制拍，`ctrl_tick` 和 `age_us` 给出实际取 PWM
的时刻。`sample_tick` 始终是压力样本时刻，二者不要混用。

主机回归实测 PM 帧长度 67 字节（典型值）。64 Hz 下约 `67×64=4288 B/s`；
B6 为 10 Hz、BR/BC 为 1 Hz，合计约 5.0–5.5 kB/s，115200 8N1 上限
11.52 kB/s。实际丢帧看 PM 帧 `drop` 和状态栏。

## MK 时间标记

K3 短按沿只发一条 MK，不改变手动油门和混控：

```text
MK,key_tick_hex,marker_seq
```

台架在停桨、每档油门和停桨恢复开始时短按 K3，CSV 和实时界面用
`key_tick` 对齐动作时刻。`marker_seq` 用于发现标记帧丢失。

## B6 / BR / BC

- B6 保持原格式：tick、序号、四路 PWM、HB、滤波高度、垂速、温补压力、
  压力 tick、dt、flags。
- BR/BE/BC/BF 保持原格式：有效采样率、中位/最大样本间隔、not_ready、
  read_fail、defer、retry、温度更新、实际超 5 ms 次数、missed、分段耗时。
- 本构建把 BR 的 4 ms 直方图缩为 8 桶（覆盖 32 ms，足够 64 Hz 的约
  16 ms 中位间隔），以留出 RAM；8/4 Hz 的其他诊断仍用 64 桶。

## COM14 采集

```powershell
python tools/uart_sensor_monitor.py --baro-comp --port COM14
```

打开即采集，关窗保存 CSV。界面：

- 上图：温补压力 Pa（绿色）和四路实际 PWM（右轴四条线），共用板端时间轴；
- 中图：HB、滤波高度；下图：估计垂速；
- K3 短按的 MK 以竖虚线显示；
- 状态栏显示 PM 帧数、`drop`、armed、B6 零点/有效/过期、实际采样率、
  over5 和 missed。

CSV 仍是一张宽表，新增/复用字段：

```text
kind, tick, seq, pressure_tick, p_01pa,
pwm0, pwm1, pwm2, pwm3, hb_mm, h_mm, vz_mm_s, est_flags,
pm_ctrl_tick, pm_age_us, pm_drop, pm_armed
```

`p_01pa` 为 0.1 Pa 计数；`p_01pa/10` 为 Pa。旧 B6/BR/BC/BH/BI/BP 帧
继续兼容，PM/MK 是新增帧，不影响旧日志解析。

## 离线回放

```powershell
python tools/replay_k3_motor.py --csv <COM14保存的CSV>
# 或显式指定锁高 tick（十进制或 0x 开头）
python tools/replay_k3_motor.py --csv bench.csv --lock-tick 0x12345678
```

- 读取 PM（没有 PM 时退回 B6）的压力和样本 tick，按 200 Hz 控制拍回放
  实际 `Baro64Est.c` 和 `K3Hold.c`；
- 两组都固定悬停 PWM 176、500 ms 切入、垂速 P=4、I=0.10：
  - `old`：旧 ±40 杆量限幅和按修正量冻结积分；
  - `new`：当前去 ±40 限幅逻辑，只看实际 PWM 60/330 边界；
- 默认用第一条 MK 作为锁高时刻，两组同一 tick 锁高；`--lock-tick` 可覆盖；
- 输出比较 CSV，台架实际 PWM 和两版请求 PWM 分列：
  `bench_pwm0..3`、`bench_p_01pa/pa`、`old_trim/old_req_pwm`、
  `new_trim/new_req_pwm`、`old_flags/new_flags`；
- 摘要打印压力锁高前后均值与升/降、锁高后估计垂速（负为下降）、旧版
  首次触及 ±40 的时刻、两版请求 PWM 首次不同的时刻。

主机合成压力阶跃自测（非实飞台架数据）：压力锁高后 `+763.9 Pa`（升），
估计垂速 `-7354.7 mm/s`（下降），旧版首次 ±40 在 `10.540 s`，
两版请求 PWM 首次不同在 `10.545 s`（old 194 / trim 40，
new 195 / trim 42）。实际台架结果以采集 CSV 回放摘要为准。

固定机身台架步骤见 [BARO64_MOTOR_DIAG_BENCH.md](BARO64_MOTOR_DIAG_BENCH.md)。

## 主机验证

- `test_baro_motor_diag.c`：PM 字段、0.1 Pa 压力原值、sample/ctrl/age
  对齐、PWM 透传、串口忙重试、丢帧计数、MK 标记；PM 帧 67 字节。
- `test_baro_motor_diag_monitor.py`：PM/MK 解析、压力单位、PWM 对齐、
  CSV 保存、MK 竖线、旧帧兼容。
- `test_replay_k3_motor.py`：合成压力阶跃，实际 C 回放，old/new 请求
  PWM 分列，摘要四项。
- 完整 `run_key_regression.ps1` 通过，现有 K3、锁存 P–PI、纯 P 回归
  继续通过。

## 构建结果

```text
BIN：34388 字节
SHA256：570FC0E71843F383BB34887E6DFA751F302FC0BE034167F9C6579DE03A519252
ELF：164042 字节
map：313038 字节（与 BIN/ELF 同次构建）
烧录地址：0x4000
结束地址：0x4000 + 34388 = 0xC654
应用区上限 0xF000，剩余 10668 字节
.bss：0x926 = 2342 字节
.bss 起始：0x841470
.bss 结束：0x841D96
链接上限（预留 600 字节栈）：0x841DA8
实际链接余量：0x12 = 18 字节
```

从源码提交 `048e769` 独立重建 BIN/ELF 与交付件逐字节一致；map 因构建
目录绝对路径不同会有 SHA 差异。RAM 余量只有 18 字节，后续再加诊断
字段需先压缩缓冲或提高链接检查预算。

## 板测

第一轮拆桨，固定机身，确认：

1. 上电静置 8 s，B6 `zero=1`、`valid=1`，BR 实际约 64 Hz，
   over5/missed 为 0，PM 帧持续且 `drop` 不增长；
2. 四路实际 PWM 与手动油门一致，K3 短按只出现 MK、不改变 PWM；
3. 高油门短暂运行，确认 PM 的 `pwm0..3`、`p_01pa`、`hb/h/vz` 同屏；
4. 关窗保存 CSV，跑离线回放摘要；
5. 再按固定机身台架说明做停桨、分档、停桨恢复和可选无桨对照。
