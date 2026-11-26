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
firmware_delivery\diagnostics\Robin_24G_Car_vf_diag.bin
28756 字节
SHA256 C78AEF6606719A07F87761EA1292BE033D3135A9D8F86940AA3572EB0B1D20F5
烧录地址 0x4000
```

BDT 读取：

```text
Address: 0x841980
Length:  0x00000024
mem 0x841980 0x24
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
