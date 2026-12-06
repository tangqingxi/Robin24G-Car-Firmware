# 64 Hz 纯气压高度/垂速验证版

## 镜像

```text
firmware_delivery\versions\baro64_est_diag\Robin_24G_Car_baro64_est_diag.bin
```

本轮只交付 64 Hz 一版，不并行出 4/8/16/32 Hz 镜像。旧的 4/8/16/32/64 Hz
纯测速镜像已移入 `firmware_delivery\archive\height_diag_20261205\`。

## 参数

```text
压力：64 Hz，8 倍过采样
温度：1 Hz，1 倍过采样
零点：开机静置约 8000 ms，至少 32 个有效样本
高度低通：τ = 500 ms
垂速低通：τ = 2000 ms
```

参数集中在 `FlightTuning.h`：

```text
C_BARO_SAMPLE_HZ 64
C_BARO_OSR 8
C_BARO_TEMP_SAMPLE_HZ 1
C_BARO_TEMP_OSR 1
C_BARO64_ZERO_MS 8000
C_BARO64_HEIGHT_TAU_MS 500
C_BARO64_VZ_TAU_MS 2000
C_BARO64_TELEM_MS 100
C_BARO64_MIN_ZERO_SAMPLES 32
```

## 估计器

只消费 `BaroMeasure` 的新有效温补样本，IMU 仍只供姿态解算：

1. 8 s 静置窗口内累计温补压力，取平均作为零点；
2. 每条新样本生成 `HB = (zero - pressure) × 8.5 mm`（向上为正）；
3. 实际样本 tick 计算 `dt`，对 HB 做 τ=0.5 s 一阶低通；
4. 对滤后高度差分得到原始垂速，再做 τ=2.0 s 一阶低通；
5. 零点后的第一条高度直接对齐，不做差分；
6. 相同序号/相同 tick 的重复样本直接跳过；
7. 超过 2500 ms 无新样本时标记过期，B6 仍低频发送但 `valid=0`；
8. 恢复后的首样本重新对齐高度、垂速清零，并置恢复标志。

`BaroMeasure` 的压力轮询按固定 `s_next_poll += 周期` 推进，不从实际
查询时刻重新计时；未就绪重试使用独立 `s_retry_tick`，不破坏 64 Hz
计划。只有实际新序号才进入估计器，重复 `GetSample` 不会重复差分。

正常飞控入口不变：手动油门、混控和 `FlightSafety` 全部沿用；高度/垂速
只写 UART，暂不接定高闭环。

## Q16 定点

估计器内部统一为 Q16 SI：HB、h、上一拍 h 为 Q16 m；差分和滤波垂速为
Q16 m/s。1 个 Q16 高度单位约为 0.0153 mm。压力仍为 0.1 Pa：

```text
HB_q16 = (零点计数 - 当前计数) × 0.0085 × 65536
```

按实际压力样本 tick 计算 `dt`，高度 τ=0.5 s、垂速 τ=2.0 s；滤波增量
用正负对称的拆分乘法并保留余数，避免小增量长期被舍掉。只有打包 B6 时
才把 Q16 对称舍入成整 mm 和 mm/s，B6 字段和符号不变。

B6 的 Q16→mm 换算先拆出整数米和小数部分，高度差分换算垂速时按 `dt`
拆出整数和余数，二者都不再直接计算 `q16 * 1000`。旧实现在约 ±32.8 m
处溢出：主机用实际 B6 帧可复现约 +33 m 被报成 −32.5 m。

阶跃实测（实际 `Baro64Est.c`，64 Hz，±850 mm 和回零每段保持 12 s）：

| 段 | 旧版 h | 旧版 vz | 新版 h | 新版 vz |
|---|---:|---:|---:|---:|
| +850 mm | 816 mm | 0 mm/s | 850 mm | 0 mm/s |
| 回零 | 0 mm | −134 mm/s | 0 mm | −1 mm/s |
| −850 mm | −850 mm | −134 mm/s | −850 mm | −1 mm/s |

旧版 +850 mm 段受整 mm 状态和不对称舍入影响，滤波高度只到 816 mm；
新版在同一段收敛到 850 mm。回零后旧版残留 −134 mm/s，新版 Q16 余数
把残差压到 −1 mm/s（在 5 mm/s 门限内），且高度内部保留亚毫米量。

主机 B6 帧另验证溢出边界两侧 +32767/+32776 mm 和 ±33 m
（+33005/−33005 mm），大高度段保持 20 s，高度误差 ≤2 mm、|vz| ≤5 mm/s；
符号与旧版溢出错位相反，继续静置回到 0 mm/s。稀疏 800 ms 采样叠加大
压力阶跃也检查了高度差分乘法的符号。

## B6 验证帧

约 10 Hz，和实际 PWM、压力采样 tick 同一条板端时间轴：

```text
B6,tick_hex,seq,pwm0,pwm1,pwm2,pwm3,hb_mm,h_mm,vz_mm_s,p_01pa,pressure_tick_hex,dt_ms,flags
```

- `tick_hex`：发送时板端 tick；
- `pwm0..pwm3`：`FlightSafety_Apply` 后的实际四路 PWM，LF/LB/RB/RF；
- `hb_mm`：原始气压高度，向上为正；
- `h_mm`：0.5 s 低通高度，向上为正；
- `vz_mm_s`：2.0 s 低通垂速，向上为正；
- `p_01pa`：本条温补压力，0.1 Pa；
- `pressure_tick_hex`：压力样本实际 tick；
- `dt_ms`：本条与上一条有效样本的实际间隔；
- flags：bit0 零点已建立，bit1 当前有效，bit2 已过期，bit3 恢复首样本。

## 低频采样/时序帧

同一 COM14 采集同时保存：

```text
BR：实际有效 Hz、样本数、HB 数、间隔中位数/最大值、重复数
BE：未就绪、读失败、延后、重试成功/耗尽、温度更新
BC：PRS/TMP/MEAS 回读、最长控制拍、最小余量、over5、missed、最晚完成
BF：查就绪、读压力、读温度、温补、串口发送的最大耗时
```

`BR` 的 `elapsed_ms` 已按毫秒输出；实际 Hz 为 `rate_x100/100`。
`BC` 的寄存器回读通过 LPC2623 所在的 **s2** 总线逐项读取 `0x06/0x07/0x08`；
每项单独记录成功标志，失败时值为 `0xFF`，不会把默认值当作有效回读。
用于核对 `PRS_CFG=0x63`、`TMP_CFG=0x80`，以及 `MEAS_CFG` 的连续压力
和温度模式位；上电后以该帧为实测值。

## 采集

```powershell
python "E:\泡沫纸飞机\code\tools\uart_sensor_monitor.py" --baro-comp --port COM14
```

界面打开即采集，不带 `--duration`；抬放、启停电机由操作者决定，关闭
窗口后释放 COM14 并保存完整 CSV。默认路径：

```text
data/logs/baro_comp_<时间>.csv
```

收到 B6 后界面自动切到 64 Hz 曲线：上图 HB 和滤波高度 h，下图滤波垂速
vz；B6 已是向上为正，只做 mm→m、mm/s→m/s 换算。B6 无效或缺帧处断线；
状态栏显示置零/有效/过期、实际有效 Hz、`over5` 和 `missed`。

统计帧先到、B6 后到时，界面先进入等待状态，不会误画旧 BC1。CSV 同一张
表保存 B6（HB、h、vz、四路 PWM、压力 tick）和 BR/BE/BC/BF 低频统计；
旧 BH/BI、BP/BS/BT 和 BC1 仍兼容。

## 板测

1. 拆桨，固定机身；
2. 上电后停转静置，至少等 8 s 零点，再看 B6 flags bit0/bit1；
3. 停转静置；
4. 73.5 cm 地面↔桌面往返，至少三次；
5. 停转 → 怠速 → 停转，至少三次；
6. 相同固定方式复测。

CSV 报告至少包含：

| 项目 | 配置值 | 实测值 |
|---|---:|---:|
| 压力采样率 | 64 Hz | 板测填写 |
| 实际有效 Hz | — | 板测填写 |
| 最大气压间隔 | — | 板测填写 |
| PRS_CFG | 0x63 | 板测填写 |
| TMP_CFG | 0x80 | 板测填写 |
| MEAS_CFG | 连续 P+T | 板测填写 |
| 最长控制拍 | ≤5 ms | 板测填写 |
| 最小拍余量 | >0 | 板测填写 |
| over5 | 0 | 板测填写 |
| missed | 0 | 板测填写 |
| 垂速响应 | — | 板测填写 |

本轮不做定高闭环，参数调整等板测数据后再定。

## 构建

```powershell
python tools\build_tc32_flight.py `
  --define=-DC_BARO_RATE_DIAG=1 `
  --define=-DC_BARO64_EST_DIAG=1 `
  --define=-DC_FLIGHT_BARO_EN=1 `
  --define=-DC_BARO_SAMPLE_HZ=64 `
  --define=-DFLIGHT_TUNING_GROUP=1
```

## 构建结果

```text
BIN：33300 字节
SHA256：3B66D2947F1F7B4E5570AFEAAD6A847DB8D79EA0433976054335EB63FAD67207
烧录地址：0x4000
结束地址：0x4000 + 33300 = 0xC214
应用区上限 0xF000，剩余 11756 字节

静态 RAM：
retention 348 + data 12 + bss 2262 = 2622 字节（不含栈）
.bss 起始：0x841470
.bss 结束：0x841D46
链接上限（预留 600 字节栈）：0x841DA8
实际链接余量：0x62 = 98 字节
```

配套：

- `Robin_24G_Car_baro64_est_diag.elf`
- `Robin_24G_Car_baro64_est_diag.map`

map 来源：2026-12-06 从 `a1d923c` 按本文件清单开关独立重建，BIN 和
ELF 与交付件逐字节一致；map 采用这次重建的文件（315910 字节，
SHA256 `8CD94935926EE745262D06DEA3DD986B7BE0A5237A577C91DACD6FF3C13BF2D1`）。
旧 map 的 Git 追溯位置：
`git show 14dd6c8:firmware_delivery/versions/baro64_est_diag/Robin_24G_Car_baro64_est_diag.map`。

## 主机回归

- `baro64_est`：8 s 零点、首样本对齐、0.5 s/2.0 s 低通、重复样本、
  过期/恢复、B6 帧长与 PWM/压力 tick；
- `baro_cfg`：只提供 s2 读取，核对 0x06/0x07/0x08、逐项成功标志和失败 0xFF；
- `baro64_q16`：+850/回零/−850 各 12 s、亚毫米量、32 Hz 间隔、重复和 tick 回绕；
- `baro64_b6_overflow`：实际 B6 帧的正负约 33 m、+32767/+32776 mm 边界、
  ±850/回零、稀疏采样大阶跃和高度差分符号；
- `ground_diag`：地面诊断 160 字节 YAW 缓冲、宽值截断、忙时非阻塞；
- `baro_rate_diag_8hz`：BR/BE/BC/BF 统计和 5 ms 余量；
- `baro64_ui`：统计帧先到等待 B6、B6 正负方向、无效断线、CSV 字段和旧格式；
- `baro_rate_monitor`：BR/BE/BC/BF/B6 解析和 CSV；
- 原 `baro_measure`、`baro_rate_4/8hz` 通过，固定 64 Hz 轮询计划、
  重试独立时基和 tick 回绕未回归。
- 完整 `run_key_regression.ps1` 运行通过；s2 配置回读逐项失败路径返回 0xFF。
