# 无桨电机振动高度诊断（A 组）

## 定位

这是独立于停转台架镜像的候选，文件名：

```text
firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_height_estimation_motor_diag.bin
```

它不在 `C_HEIGHT_EST_UART_DIAG` 的独立入口里运行，而是打开正常手动飞控入口
（`C_FLIGHT_CONTROL_EN=1`）和飞控气压采样（`C_FLIGHT_BARO_EN=1`），
由 `FlightLoop` 在 200 Hz 控制拍内调用 `MotorDiag`。因此：

- 手动油门、解锁、混控和 `FlightSafety` 全部沿用原路径；
- 急停、失联、解锁失败仍由原 `FlightSafety` 清零四路 PWM；
- α–β 只是旁路诊断，估计结果只写入 UART，不参与姿态、混控或高度控制；
- IMU、姿态和 `BaroMeasure` 温补压力都复用 `FlightLoop` 已有采样，不另起 200 Hz 采样任务；
- UART 仍使用原来的 `UserUart`/UART0 初始化，没有在飞控路径下重新初始化引脚。

`FlightConfig.h` 有编译期检查：`C_HEIGHT_EST_MOTOR_DIAG=1` 时若
`C_FLIGHT_CONTROL_EN=0`、`C_FLIGHT_BARO_EN=0` 或同时打开
`C_HEIGHT_EST_UART_DIAG=1`，会直接 `#error`。

## 构建

```powershell
python tools\build_tc32_flight.py `
  --define=-DC_HEIGHT_EST_MOTOR_DIAG=1 `
  --define=-DC_FLIGHT_BARO_EN=1 `
  --define=-DFLIGHT_TUNING_GROUP=1
```

α、β、Ki、τ_out 不另外复制：直接使用 `FlightTuning.h` 的 A 组定点值；
压力仍为 4 Hz、8 倍过采样，温度 1 Hz，32 个有效压力点置零，静置 AZ 零偏
标定和原有 `AlphaBetaAlt` 有效性判断不变。

新 HB 在 `MotorDiag_OnBaro` 中按实际压力样本 tick 融合；BH/BI 在 10 Hz 快照
时用采样完成后的当前 tick 查询，保留此前的 tick 修复。同一条压力序号只校正一次。

## 遥测帧

同一板端 tick 时间轴，115200 8N1，非阻塞 `UartTrySend`。BH/BI/BM 约 10 Hz，
BP 跟随 4 Hz 压力样本，BS/BT 约 1 Hz。

```text
BP,tick_hex,seq,raw,temp,temp_tick_hex,comp,fixed_mm,rt_mm,valid
BH,tick_hex,seq,hb_mm,h_fused_mm,h_out_mm,vz_mm_s,flags
BI,tick_hex,seq,hb_tick_hex,v_baro_mm_s,b_online_q16,residual_mm,dt_baro_ms,flags
BM,tick_hex,seq,pwm0,pwm1,pwm2,pwm3,az_raw_q16,az_used_q16,az_n,flags
BS,tick,seq,zero_n,zero_ready,imu_ready,bias_ready,cal_valid,az_n,hb_n,over5,missed,tx_drop
BT,tick,seq,imu_max_us,baro_max_us,fusion_max_us,uart_max_us,full_max_us
```

- BP 的 `raw`、`temp`、`temp_tick`、`comp` 来自飞控同一个温补压力样本；
  `fixed_mm`/`rt_mm` 本诊断不提供，保持空字段；`valid` bit3 为温补压力有效。
- BH/BI 字段和 A 组停转镜像一致。BI 的 `v_baro_mm_s` 固定为 0，flags bit7
  表示未提供，上位机不画该曲线。
- BM 的 `pwm0..pwm3` 是 `FlightSafety_Apply` 后的**实际**四路 PWM，
  顺序为 **LF、LB、RB、RF**，不是油门目标。
- `az_raw_q16` 是 `VerticalAccel` 输出的 Q16 垂直加速度，尚未乘 α–β 的
  `C_AB_AZ_SCALE_Q16`、也未减零偏；
- `az_used_q16` 是实际送入 α–β 预测的值：乘 scale 后减 `b_fixed`、`b_online`；
- `az_n` 是本次 100 ms 窗口内的有效 AZ 样本数（200 Hz 下最多 20 个），
  `az_raw_q16`/`az_used_q16` 是这组样本的均值。没有有效样本时 `az_n=0`、
  两个 AZ 字段为 0。
- BM flags：bit0 AB 当前有效，bit1 已解锁，bit2 本窗口有 AZ 样本，
  bit3 四路 PWM 非零。
- BS/BT 的 `over5`、`missed`、`tx_drop` 由本诊断统计；`full_max_us` 是
  `FlightLoop` 控制拍入口到结束的整拍耗时。`imu_max_us` 本诊断不单独计时，
  保留 0；`baro_max_us`、`fusion_max_us` 分别是 `MotorDiag_OnBaro`、
  `MotorDiag_OnImu` 内诊断调用的最长时间。

## 上位机

```powershell
python tools\uart_sensor_monitor.py --baro-comp --port COM14 --duration 90
```

有 BH/BI 时自动进入 α–β 图：上图 HB / h_fused / h_out，下图只画 vz。
CSV 仍是一张宽表，新增：

```text
pwm0,pwm1,pwm2,pwm3,az_raw_q16,az_used_q16,motor_flags
```

BM 行按同一 `tick` 与 BH/BI 对齐；BP 的 `comp_01pa`/`temp_raw` 可用于比较
电机启停前后的温补压力和温度。

## 无桨板测顺序

1. 拆桨，固定机身；固定方式全程不要改变。
2. 上电，停转静置，等 AB `valid=1`（BS 的 `zero_ready/bias_ready` 都为 1）。
3. 记录停转约 **20 s**。
4. 手动怠速约 **10 s**，保持机身固定，不改变手势和固定位置。
5. 停转约 **20 s**。
6. 用 BM 的实际 PWM 标记启停：PWM 从 0 变为非 0 是怠速起点，回到 0 是停转起点。

建议采集 90 s，覆盖初始化、停转、怠速和再次停转。若 AB 初始化较慢，先等到
`valid=1` 再开始计时。

## 分析口径

按实际 PWM 分段：

- 停转 1：怠速前 `pwm0..pwm3` 全 0 的稳定段；
- 怠速：四路 PWM 非 0 的稳定段；
- 停转 2：怠速后四路 PWM 回 0 的稳定段。

分别统计：

- 温补压力 `comp_01pa` 和 HB 的中位数/漂移；
- BM 的 `az_raw_q16`、`az_used_q16` 均值（换算成 m/s²：Q16/65536）；
- vz 的最大绝对值、均值和持续偏差；
- 启停瞬间哪条先变化：看 PWM 边沿后压力/HB 是否先动，还是 AZ/vz 先动。

这一轮只回答“电机转动是否通过振动/气流影响气压高度或 AZ”，不改变 A 组参数。
是否调 α/β/Ki/τ_out，要等三段对比结果再决定。

## 构建结果

```text
BIN：35396 字节
SHA256：F3F3C2DAB5609272BCA4CDF87899D048E4EFA9B16EDC506FC05AF87F22AE24A6
烧录地址：0x4000
结束地址：0x4000 + 35396 = 0xCA44
上限 0xF000，剩余 9660 字节

静态 RAM：
retention 348 + data 12 + bss 2298 = 2658 字节（不含栈）

ELF：firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_height_estimation_motor_diag.elf
MAP：firmware_delivery\archive\height_diag_20261205\Robin_24G_Car_height_estimation_motor_diag.map
```

原有停转 A 组镜像未改动：

```text
Robin_24G_Car_height_estimation.bin
30916 字节
SHA256 431D99C83A593E6C915EE4AE2E4739B2A6B9BBD3833BE98FF56BAFEB3841F933
```

## 已做的主机回归

- `motor_diag`：正常 200 Hz IMU + 4 Hz 压力输入；BH/BI/BM/BP/BS/BT 帧；
  PWM 写入 BM；AZ 窗样本计数；BI bit7；重复压力序号不增加 HB；停压后
  `valid=0` 且过期位置 1。
- `height_est_monitor`：新增 BM 解析和 CSV 列；旧 BI/BV/BP 格式仍可读；
  实时图仍然只画 HB/h_fused/h_out 和 vz。
- 关键回归子集通过，包括 LPC2623 `0x23`（4 Hz/8 倍过采样）和原有飞控/
  安全/混控用例。
