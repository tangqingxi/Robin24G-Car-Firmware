# 两状态垂直高度互补滤波回放

输入：

```text
data\logs\azhb_20261126_130906.csv
```

原 CSV 保留不变；`AZ.value` 为 mm/s²，`HB.value` 为 mm，回放入口换算为 m/s² 和 m。时间间隔由原始 24 MHz tick 计算，32 位回绕由回放入口处理。

## 实现

```text
flight\estimation\VerticalFilter.c
flight\estimation\VerticalFilter.h
```

- 状态：`h_q16`（Q16 m）、`vz_q16`（Q16 m/s）；
- AZ 预测：`h += vz*dt + 0.5*az*dt²`，`vz += az*dt`；
- HB 修正：`h += Kh*e`，`vz += Kv*e`；
- `Kh = 0.5`，`Kv = 0.5 s^-1`，均用 Q16 表示；
- 每段积分和修正保留余数，余数在下一拍继续累加；
- HB 使用自己的实际 tick：若落在两个 AZ 之间，先按上一 AZ 的加速度推进到 HB 时刻，再修正；下一条 AZ 只积分剩余时间；
- 超过 100 ms 的 AZ/HB 间隔暂停惯性积分并置 `gap`；
- HB 序号重复只修正一次；
- TC32 没有 `__divdi3`，模块内用 64 位移位长除法，不依赖该辅助函数。

## 回放

```powershell
python "E:\泡沫纸飞机\code\tools\regression\replay_vertical_filter.py" "E:\泡沫纸飞机\code\data\logs\azhb_20261126_130906.csv"
```

输出：

```text
data\logs\azhb_filter_compare.csv
```

每行包含：

```text
t_s,az_mps2,hb_m,h_A_m,vz_A_mps,h_B_m,vz_B_mps,valid_A,valid_B,kind,seq
```

## 实测回放结果

```text
bias_mps2 = -0.090506
start_rel_s = 24.882
h0_m = -0.858994
```

窗口绝对均值：

```text
ground  46–53 s: hb=-0.759  hA=-0.816  hB=-0.723
desktop 57–68 s: hb=-1.566  hA=-1.683  hB=-1.592
return  75–90 s: hb=-0.821  hA=-0.903  hB=-0.812
```

相对各自地面：

```text
desktop: hb=-0.807  hA=-0.867  hB=-0.869
return : hb=-0.062  hA=-0.087  hB=-0.089
```

回地高度峰峰值：

```text
hb=0.306 m  hA=0.343 m  hB=0.303 m
```

原始 hb 与参考 -0.807 m / -0.062 m 一致。

vz 统计：

```text
ground: A mean=-0.0503 pp=0.3653; B mean=+0.0440 pp=0.2956
desktop: A mean=-0.0980 pp=0.3411; B mean=-0.0067 pp=0.2554
return : A mean=-0.0726 pp=0.2908; B mean=+0.0186 pp=0.2088
```

静止 vz 没有稳定回到零；B 在桌面和回地更接近零，但地面仍有约 +0.044 m/s 偏置。A/B 的 h 差异很小，偏置扣除主要改善 vz 趋势。

## 回归

```powershell
powershell -ExecutionPolicy Bypass -File tools\regression\run_key_regression.ps1
```

覆盖连续小加速度余数、HB/AZ 交错、重复 HB、长间隔和 tick 回绕。

## TC32 链接检查

```powershell
python tools\build_tc32_flight.py --source-root "E:\泡沫纸飞机\code" `
  --toolchain "E:\Tools\TelinkIoTStudio\opt\tc32" `
  --out-dir "E:\tmp\tc32_vf_link" `
  --define='-DC_VERTICAL_FILTER_LINK_CHECK=1'
```

诊断镜像明确引用 `VerticalFilter_Init/Az/Hb`。检查结果：

```text
VerticalFilter_Az/Hb/Init  T
mul32x32_64               T
__divdi3/__udivdi3         未引用
```

链接成功，诊断镜像：

```text
25428 字节
SHA256 5A3343861EE450E7EE5F0753E5FDBD5176755CE41CB797F9A6724721D0B1180F
```

该镜像只用于链接检查，不烧录。


## 宽乘法与迟到 HB

预测中的两处 `s32 * s32 -> s64` 已改为显式 32x32 乘法：

- 正数部分调用板端 `mul32x32_64`，取完整低/高 32 位；
- 符号单独处理；
- 反汇编中 `VerticalFilter_Az/Hb` 不再调用 `__muldi3`，只调用 `mul32x32_64`；
- 正负 20 m/s² 持续 5 ms 的向量：vz 约 ±0.10 m/s。

迟到 HB 策略：

```text
HB.tick < last_tick：
  不修改 last_tick，不重复积分；
  在当前 h/vz 上直接执行 HB 修正；
  下一拍 AZ 仍从原 last_tick 推进。
HB.tick >= last_tick：
  先推进到 HB.tick，再修正，更新 last_tick。
```

## 无桨诊断镜像

```text
firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_vf_diag.bin
33668 字节
SHA256 0CEEFDDA8516FF8E3B1F4A125DA5C68BFCE2B13283C8931605D352982A8F5806
烧录地址 0x4000
```

BDT 读取：

```text
Address: 0x841B1C
Length:  0x0000009C
mem 0x841B1C 0x9C
```

字段：

```text
+0x00 magic = 0x56464447
+0x04 fixed_h_q16
+0x08 fixed_vz_q16
+0x0C az_max_ticks
+0x10 hb_max_ticks
+0x14 full_max_ticks
+0x18 az_count
+0x1C hb_count
+0x20 flags
```

固定向量（主机同一模块）：`h_q16=51`，`vz_q16=16333`，即约 `h=0.000778 m`、`vz=0.2492 m/s`。

诊断镜像不烧录，只用于板上读取。


## tau_s 调参入口

只调 `tau_s`，按气压周期 `T` 生成：

```text
lambda = exp(-T / tau_s)
Kh = 1 - lambda^2
Kv = (1 - lambda)^2 / T
```

电脑端量化：

```text
kh_q16 = round(Kh * 65536)
kv_q16 = round(Kv * 65536)
```

C 模块通过 `VerticalFilter_InitGains()` 接收 Q16 增益；默认 `Kh=Kv=0.5` 仅作参照。

### 1 Hz 对照

命令：

```powershell
python "E:\泡沫纸飞机\code\tools\regression\vertical_filter_tau.py" "E:\泡沫纸飞机\code\data\logs\azhb_20261126_130906.csv"
```

输出：

```text
data\logs\azhb_filter_tau_compare.csv
data\logs\azhb_filter_tau_stats.csv
```

| 组 | tau_s | Kh_Q16 | Kv_Q16 | 桌面误差 m | 回地偏差 m | 地面 vz 均值/pp | 桌面 vz 均值/pp | 回地 vz 均值/pp |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 原参照 | 0.5 | 32768 | 32768 | -0.132 | -0.087 | -0.050/0.365 | -0.098/0.341 | -0.073/0.291 |
| tau1 | 1.0 | 56667 | 26187 | -0.087 | -0.069 | -0.156/0.288 | -0.198/0.297 | -0.183/0.226 |
| tau2 | 2.0 | 41427 | 10146 | -0.113 | -0.087 | -0.325/0.145 | -0.377/0.149 | -0.355/0.133 |
| tau3 | 3.0 | 31889 | 5266 | -0.139 | -0.115 | -0.490/0.131 | -0.550/0.121 | -0.533/0.118 |

结论：

- tau1 的桌面误差最小 `-0.087 m`，回地偏差也最小 `-0.069 m`；
- tau1 的地面 vz 仍不为零，但比 tau2/tau3 更接近零；
- tau 越大，vz 静态偏置越明显；
- 下一轮板测起步建议 `tau_s = 1.0 s`，同时保留原 `Kh=Kv=0.5` 对照。

### 8 Hz 系数验证

```powershell
python tools/regression/test_vertical_filter_gains.py
```

```text
PASS vertical filter gains: 1 Hz / 8 Hz, Q16 quantization
```

8 Hz 这里只验证公式和 Q16 量化；实际 8 Hz 调参需等 8 Hz 实测数据。


### 诊断字段布局（tau=2 s 镜像）

```text
+0x00  magic = 0x56464447
+0x04  kh_q16 = 14497
+0x08  kv_q16 = 3619
+0x0C  fixed_pos_h_q16
+0x10  fixed_pos_vz_q16
+0x14  fixed_neg_h_q16
+0x18  fixed_neg_vz_q16
+0x1C  fixed_hb_h_q16
+0x20  fixed_hb_vz_q16
+0x24  live_h_q16
+0x28  live_vz_q16
+0x30  init_hb_seq
+0x30  az_max_ticks
+0x34  hb_max_ticks
+0x38  full_max_ticks
+0x3C  remain_min_ticks
+0x40  missed_ticks
+0x44  az_count
+0x48  hb_count
+0x4C  flags
```

固定向量主机预期（tau=2 s，Kh=41427，Kv=10146）：

```text
正 20 m/s²: h_q16=65,   vz_q16=13107
负 20 m/s²: h_q16=-65,  vz_q16=-13107
HB 修正:   h_q16=1449, vz_q16=361
```

板端第一条有效 HB 只用于初始化 h，vz 置 0；AZ 使用当前拍 `VerticalAccel.az_mm_s2`，再按 65536/1000 四舍五入成 Q16 m/s²。


## 最终 B 路统计（H 路按有效 AZ 拍）

主对照统一读取 `hB_q16/vzB_q16`。原始 hb 按 32 个 HB 样本统计；融合 h/vz 按 6498 个有效 AZ 拍统计，避免只取 HB 点而漏掉两次气压修正之间的波动。

| 组 | tau_s | Kh_Q16 | Kv_Q16 | hb 地面/桌面/回地 m | 融合 h 地面/桌面/回地 m | 桌面误差 m | 回地偏差 m | 回地 h pp | 地面 h pp | 地面 vz 均值/pp | 桌面 vz 均值/pp | 回地 vz 均值/pp |
|---|---:|---:|---:|---|---|---:|---:|---:|---:|---:|---:|---:|
| 旧固定增益 | — | 32768 | 32768 | -0.759/-1.566/-0.821 | -0.710/-1.604/-0.803 | -0.160 | -0.094 | 0.303 | 0.330 | 0.044/0.296 | -0.007/0.255 | 0.019/0.209 |
| tau1 | 1.0 | 56667 | 26187 | -0.759/-1.566/-0.821 | -0.715/-1.584/-0.813 | -0.135 | -0.098 | 0.373 | 0.418 | 0.040/0.202 | -0.001/0.209 | 0.014/0.142 |
| tau2 | 2.0 | 41427 | 10146 | -0.759/-1.566/-0.821 | -0.715/-1.591/-0.811 | -0.141 | -0.096 | 0.213 | 0.161 | 0.039/0.062 | -0.006/0.061 | 0.015/0.048 |
| tau3 | 3.0 | 31889 | 5266 | -0.759/-1.566/-0.821 | -0.693/-1.580/-0.809 | -0.151 | -0.116 | 0.178 | 0.131 | 0.047/0.043 | -0.002/0.031 | 0.016/0.031 |

原始 hb 相对地面：桌面 `-0.807 m`，回地 `-0.062 m`，与参考一致。

取舍：tau1 的桌面误差略优，但 h/vz 波动明显大于 tau2；tau2 的桌面误差只差约 6 mm，回地偏差接近，静置 vz 波动从 `0.202` 降到 `0.062`，因此无桨起步选 `tau_s=2.0 s`，板端使用 `Kh_Q16=41427`、`Kv_Q16=10146`。tau1 作为跟踪更快的备选。


## 开机静置去偏诊断

镜像使用现有 `Euler_IsStill()` 判定：姿态就绪后连续静置约 5 s，累计有效 `VerticalAccel.az_mm_s2` 的 Q16 均值；期间检测到移动则清零重来。偏置建立后，实时滤波使用 `az - bias`，原始 AZ 和偏置同时留在诊断区。

最终字段（`mem 0x841B1C 0x9C`）：

```text
+0x00  magic = 0x56464447
+0x04  kh_q16 = 14497
+0x08  kv_q16 = 3619
+0x0C  fixed_pos_h_q16
+0x10  fixed_pos_vz_q16
+0x14  fixed_neg_h_q16
+0x18  fixed_neg_vz_q16
+0x1C  fixed_hb_h_q16
+0x20  fixed_hb_vz_q16
+0x24  live_h_q16
+0x28  live_vz_q16
+0x30  az_raw_q16
+0x30  az_bias_q16
+0x34  az_used_q16
+0x38  bias_ready
+0x3C  bias_samples
+0x40  bias_ticks
+0x44  init_hb_seq
+0x48  az_max_ticks
+0x4C  hb_max_ticks
+0x50  full_max_ticks
+0x54  remain_min_ticks
+0x58  missed_ticks
+0x5C  az_count
+0x60  hb_count
+0x64  flags
```

镜像 AZ 使用去偏后的值；`az_bias_q16` 为本次上电静置均值。`bias_ready=0` 时不做 AZ 预测，只等待静置窗口完成。

## 整拍平均耗时

`full_sum_ticks` 与 `ctrl_count` 使用与 `full_max_ticks` 相同的整拍区间（PWM、气压、滤波和诊断处理之后）。同一次上电前后各读一次：

```text
avg_ticks = (full_sum_after - full_sum_before) / (ctrl_count_after - ctrl_count_before)
avg_ms    = avg_ticks / 24000
```

BDT：

```text
mem 0x841B1C 0x9C
```
## 高度漂移连续日志

采集命令：

```powershell
python "E:\泡沫纸飞机\code\tools\uart_sensor_monitor.py" --vf --port COM12 --duration 120
```

串口行：

```text
kind,tick,seq,hb_mm,h_q16,vz_q16,az_q16,bias_q16,ready,valid
```

- `HBV`：每收到新有效气压样本写一条；
- `VF`：约 10 Hz 写融合状态；
- 两路都用同一板端 tick，保留原始 tick/序号；
- 串口忙只增加 `log_tx_drop`，不等待；
- `log_hb_drop` 统计气压序号缺口；
- `log_vf_count` 统计已发送的 VF 行。

CSV 默认保存到 `data\logs\vf_*.csv`，窗口同时显示 hb、h、vz。

建议流程：平放开机建立零点和零偏，继续静置约 45 秒，再地面→73.5 cm 桌面→地面，记录放稳时刻。比较静置段 hb/h 漂移、回地偏差和 vz 是否接近零。
## 8 Hz 气压诊断镜像

构建开关：

```text
C_FLIGHT_BARO_EN=1
C_VERTICAL_FILTER_DIAG=1
C_BARO_SAMPLE_HZ=8
BARO_ALT_ZERO_SAMPLES=64
```

- 气压原生 8 Hz，保留 8 倍过采样；
- 温度仍 1 Hz，复用最新有效温度；
- 零点取 64 个有效样本，约 8 s；
- 融合增益按 T=0.25 s、tau_s=2 s 生成：`Kh_Q16=14497`、`Kv_Q16=3619`；
- HB 原始样本仍按每条新有效气压记录；
- VF 融合状态约 10 Hz 记录。

镜像：

```text
firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_vf_diag.bin
33668 字节
SHA256 0CEEFDDA8516FF8E3B1F4A125DA5C68BFCE2B13283C8931605D352982A8F5806
0x4000
mem 0x841B1C 0x9C
```

8 Hz 固定向量主机预期：

```text
正 20 m/s²: h_q16=65,   vz_q16=13107
负 20 m/s²: h_q16=-65,  vz_q16=-13107
HB 修正:   h_q16=1449, vz_q16=361
```

采集：

```powershell
python "E:\泡沫纸飞机\code\tools\uart_sensor_monitor.py" --vf --port COM12 --duration 120
```

采集后先断开 COM12，再接 BDT 读统计，保持板子上电。
## 4 Hz 诊断版补充

`g_vf_diag` 末尾新增：

```text
+0x7C  over5ms_count
+0x80  hb_tx_ok
+0x84  hb_queue_drop
+0x88  hb_tx_fail
+0x8C  vf_tx_ok
+0x90  vf_queue_drop
+0x94  vf_tx_fail\n+0x98  log_format_drop
```

HBV 优先；VF 只保留最新快照。发送前检查整拍余量，余量不足时不格式化、不发送。整拍耗时覆盖气压、融合、日志和发送尝试。
## 4 Hz 原始气压日志

CSV/HBV 行现在保留：

```text
原始压力码、温补后压力、温度原始值、温度更新时间、
HBV 原始 tick/序号、hb、h、vz、零偏和有效标志。
```

CSV 列：

```text
recv_s,recv_epoch,rel_s,kind,tick,seq,hb_m,h_m,vz_mps,az_mps2,
bias_m,ready,valid,raw_pressure,comp_pressure,temp_raw,temp_tick,
not_ready,read_fail,defer_count
```

- `not_ready`：气压未就绪累计；
- `read_fail`：气压/温度读失败累计；
- `defer_count`：控制拍余量不足延后累计；
- 信息随每条 HBV 行写入，供冷机/预热对比。