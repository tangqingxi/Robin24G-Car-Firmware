# 气压采样率与控制时序诊断

## 镜像组

同一份源码、同一套诊断负载，只改变 `C_BARO_SAMPLE_HZ`：

```text
Robin_24G_Car_height_estimation_baro_4hz_diag.bin
Robin_24G_Car_height_estimation_baro_8hz_diag.bin
Robin_24G_Car_height_estimation_baro_16hz_diag.bin
Robin_24G_Car_height_estimation_baro_32hz_diag.bin
Robin_24G_Car_height_estimation_baro_64hz_diag.bin
```

这些都走正常手动飞控入口，沿用 200 Hz 控制、混控和 `FlightSafety`。
日常默认 4 Hz 配置和既有镜像没有改动。

## 规格核对

LPC2623 数据手册：

- 压力 8 倍过采样：单次转换约 **14.8 ms**；
- 温度 1 Hz、单次过采样：每次约 **3.6 ms**；
- 温度和压力必须一起测量，时间预算：
  `Rate_temp × Time_temp + Rate_pressure × Time_pressure < 1 s`；
- 64 Hz 时约 `64×14.8 + 3.6 = 950.8 ms`，仍在 1 s 内；
- 128 Hz 时约 `1894 + 3.6 ms`，超出预算，因此本轮最高只做 64 Hz。

寄存器编码（驱动 `LPC2623_rateset`）：

| 配置 | PRS_CFG 写入 | TMP_CFG 写入 | MEAS_CFG |
|---|---:|---:|---:|
| 4 Hz / OSR8 | 0x23 | 0x80 | 0x07 |
| 8 Hz / OSR8 | 0x33 | 0x80 | 0x07 |
| 16 Hz / OSR8 | 0x43 | 0x80 | 0x07 |
| 32 Hz / OSR8 | 0x53 | 0x80 | 0x07 |
| 64 Hz / OSR8 | 0x63 | 0x80 | 0x07 |

固件在 `BaroMeasure_Init` 后回读 `0x06/0x07/0x08`，每帧 BC 的
`prs_cfg/tmp_cfg/meas_cfg` 是**实测回读值**；上表是预期值，板测时以 BC 为准。

## 诊断帧

同一板端 tick，1 Hz 输出四帧；UART 非阻塞，忙时保留 pending：

```text
BR,tick_hex,seq,cfg_hz,elapsed_ms,samples,hb,rate_x100,median_ms,max_ms,dups,flags
BE,tick_hex,seq,notready,readfail,defer,retry,retry_exhaust,temp_updates,flags
BC,tick_hex,seq,prs_cfg,tmp_cfg,meas_cfg,full_max_us,remain_min_us,over5,missed,late_max_us,uart_max_us,flags
BF,tick_hex,seq,ready_us,press_us,temp_us,comp_us,uart_us,full_us,flags
```

- BR：有效新压力样本数、真正更新 HB 的次数、实际速率（Hz×100）、
  样本间隔 4 ms 分箱中位数、最大间隔、重复样本数；
- BE：未就绪、读失败、延后、重试成功/耗尽、温度更新；
- BC：寄存器回读、控制拍最长完成时间、最小余量、>5 ms 拍数、漏拍数、
  最晚完成、遥测最长耗时；
- BF：查就绪、读压力、读温度、温补、串口发送的最大耗时。

有效压力和 HB 分开计数：`samples` 是进入 `BaroMeasure` 样本发布的新序号，
`hb` 是诊断专用 `BaroAltitude_Update` 真正返回有效更新的次数；它只旁听，
不改变正常飞控的高度链路。

## 采集

```powershell
python tools\baro_rate_monitor.py --port COM14 --duration 90
```

CSV 默认写到 `data/logs/baro_rate_<时间>.csv`；也可加 `--csv` 指定路径。
每档建议 60–120 s；温度 1 Hz 与压力更新撞在一起的情况至少要覆盖一次。

## 板测顺序

每个频率镜像都按同一流程：

1. 拆桨，固定机身；
2. 上电停转，等飞控/气压初始化；
3. 停转 20 s；
4. 手动怠速 10 s；
5. 停转 20 s；
6. 相同条件下采集 60–120 s；4/8/16/32/64 各一遍，再做一轮怠速复测。

诊断负载不随频率改变：四帧都按 1 Hz 发送，BR/BE/BC/BF 字段固定。

## 汇总表模板

| 配置 Hz | 实际有效 Hz | 最大气压间隔 | 最长控制拍 | 最小余量 | 超时拍 | 漏拍 | 最耗时阶段 |
|---:|---:|---:|---:|---:|---:|---:|---|
| 4 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 |
| 8 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 |
| 16 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 |
| 32 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 |
| 64 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 | 板测填写 |

判定：

- 以“该窗口 `over5=0` 且 `missed=0`，压力样本仍持续交付”的最高档为本轮上限；
- 实际 Hz 不是配置值，按 `rate_x100/100` 报告；
- 若 4 Hz 也超时，先用 BF 的五个阶段和 BC 的最慢控制拍定位，
  区分 IMU、气压、温补和串口开销，再判断升频卡在哪里。

## 构建

```powershell
python tools\build_tc32_flight.py `
  --define=-DC_BARO_RATE_DIAG=1 `
  --define=-DC_FLIGHT_BARO_EN=1 `
  --define=-DC_BARO_SAMPLE_HZ=8 `
  --define=-DFLIGHT_TUNING_GROUP=1
```

频率配置在 `FlightTuning.h` 的 `C_BARO_SAMPLE_HZ`；OSR8 下配置被限制为
不超过 64 Hz（`FlightTuning.h` 内有编译期检查）。

## 构建结果

五档 BIN 均为 **31204 字节**，烧录地址 **0x4000**，结束地址：

```text
0x4000 + 31204 = 0xB9E4
上限 0xF000，剩余 0x361C = 13852 字节
```

RAM：

```text
retention 348 + data 12 + bss 2130 = 2490 字节（不含栈）
.bss 起始 0x841470
.bss 结束 0x841CC2
链接上限（预留 600 字节栈）0x841DA8
实际链接余量 0xE6 = 230 字节
```

SHA256：

```text
4 Hz  7EFBFFDA8307ACF8F5EC0CA0788735DA56469E48EC39BC947915AD79971FB97B
8 Hz  1E0A32173DDFB64255186A88CFD40BEF5DA668ECF93692577A2C490B44E664F1
16 Hz D312C625525F83DC6EEA68175A059F59835A84DAFE9BD20B619EDEFE59284DEB
32 Hz 44A3639A506367F3D93D684B82926D3511453295D412030920172F77EDA312C7
64 Hz A393FAC4E1D6D932812E6D7BF0869D836B05DBD443AE035C9DD329237E58AABB
```

## 主机回归

- `baro_rate_diag_8hz`：8 Hz 窗口计数、HB、间隔中位数/最大值、阶段耗时、
  控制余量、BR/BE/BC/BF 帧长；
- `baro_rate_monitor`：四类帧解析、CSV、汇总字段；
- `baro_measure` / `baro_rate`：原采样预算、序号、温度和 tick 回绕不回归；
- TC32 五档编译通过；最高通过频率以板测 `over5/missed/rate` 为准。
